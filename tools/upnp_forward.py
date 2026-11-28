# upnp_forward.py - UPnP IGD client (pure stdlib): discover the router, report its
# WAN IP (CGNAT check), and add a TCP port mapping for the Hexa4G relay.
# Usage: python tools\upnp_forward.py [external_port internal_ip internal_port]
import re
import socket
import sys
import urllib.request

EXT_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5701
INT_IP = sys.argv[2] if len(sys.argv) > 2 else "192.168.1.77"
INT_PORT = int(sys.argv[3]) if len(sys.argv) > 3 else 5701

SSDP_ADDR = ("239.255.255.250", 1900)
SEARCH_TARGETS = [
    "urn:schemas-upnp-org:device:InternetGatewayDevice:1",
    "urn:schemas-upnp-org:device:InternetGatewayDevice:2",
    "upnp:rootdevice",
]
WAN_SERVICES = [
    "urn:schemas-upnp-org:service:WANIPConnection:1",
    "urn:schemas-upnp-org:service:WANIPConnection:2",
    "urn:schemas-upnp-org:service:WANPPPConnection:1",
]


def ssdp_discover():
    locations = []
    for st in SEARCH_TARGETS:
        msg = ("M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\n"
               "MAN: \"ssdp:discover\"\r\nMX: 2\r\nST: %s\r\n\r\n" % st).encode()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(3)
        try:
            s.sendto(msg, SSDP_ADDR)
            while True:
                try:
                    data, addr = s.recvfrom(4096)
                except socket.timeout:
                    break
                m = re.search(rb"(?i)location:\s*(\S+)", data)
                if m:
                    loc = m.group(1).decode()
                    if loc not in locations:
                        locations.append(loc)
                        print("SSDP: %s -> %s" % (addr[0], loc))
        finally:
            s.close()
        if locations:
            break
    return locations


def fetch(url):
    with urllib.request.urlopen(url, timeout=8) as r:
        return r.read().decode(errors="replace")


def find_control_url(desc_xml, base_url):
    for svc in WAN_SERVICES:
        # match the serviceType block and pull its controlURL
        pat = re.compile(
            r"<service>.*?<serviceType>\s*" + re.escape(svc) +
            r"\s*</serviceType>.*?<controlURL>\s*(.*?)\s*</controlURL>.*?</service>",
            re.S)
        m = pat.search(desc_xml)
        if m:
            ctrl = m.group(1)
            if not ctrl.startswith("http"):
                root = re.match(r"(https?://[^/]+)", base_url).group(1)
                ctrl = root + (ctrl if ctrl.startswith("/") else "/" + ctrl)
            return svc, ctrl
    return None, None


def soap(ctrl_url, service, action, args_xml):
    body = (
        '<?xml version="1.0"?>'
        '<s:Envelope xmlns:s="http://schemas.xmlsoap.org/soap/envelope/" '
        's:encodingStyle="http://schemas.xmlsoap.org/soap/encoding/">'
        "<s:Body><u:%s xmlns:u=\"%s\">%s</u:%s></s:Body></s:Envelope>"
        % (action, service, args_xml, action)
    ).encode()
    req = urllib.request.Request(ctrl_url, data=body, method="POST")
    req.add_header("Content-Type", 'text/xml; charset="utf-8"')
    req.add_header("SOAPAction", '"%s#%s"' % (service, action))
    try:
        with urllib.request.urlopen(req, timeout=8) as r:
            return r.status, r.read().decode(errors="replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode(errors="replace")


def main():
    print("Discovering UPnP gateway...")
    locations = ssdp_discover()
    if not locations:
        print("NO UPnP RESPONSE - UPnP is disabled on the router.")
        print("Fallback: router web UI port forward, or ngrok/VPS.")
        sys.exit(2)

    for loc in locations:
        try:
            desc = fetch(loc)
        except Exception as e:
            print("fetch %s failed: %s" % (loc, e))
            continue
        svc, ctrl = find_control_url(desc, loc)
        if not ctrl:
            print("%s: no WAN*Connection service" % loc)
            continue
        print("Service: %s\nControl: %s" % (svc, ctrl))

        code, resp = soap(ctrl, svc, "GetExternalIPAddress", "")
        m = re.search(r"<NewExternalIPAddress>\s*([^<\s]+)\s*</NewExternalIPAddress>", resp)
        wan = m.group(1) if m else "unknown (HTTP %d)" % code
        print("ROUTER WAN IP: %s" % wan)

        args = (
            "<NewRemoteHost></NewRemoteHost>"
            "<NewExternalPort>%d</NewExternalPort>"
            "<NewProtocol>TCP</NewProtocol>"
            "<NewInternalPort>%d</NewInternalPort>"
            "<NewInternalClient>%s</NewInternalClient>"
            "<NewEnabled>1</NewEnabled>"
            "<NewPortMappingDescription>Hexa4G relay</NewPortMappingDescription>"
            "<NewLeaseDuration>0</NewLeaseDuration>"
            % (EXT_PORT, INT_PORT, INT_IP))
        code, resp = soap(ctrl, svc, "AddPortMapping", args)
        if code == 200:
            print("ADD MAPPING: OK (TCP %d -> %s:%d)" % (EXT_PORT, INT_IP, INT_PORT))
        else:
            err = re.search(r"<errorDescription>\s*(.*?)\s*</errorDescription>", resp)
            print("ADD MAPPING: FAILED HTTP %d %s" % (code, err.group(1) if err else resp[:200]))
            sys.exit(3)

        vargs = ("<NewRemoteHost></NewRemoteHost>"
                 "<NewExternalPort>%d</NewExternalPort>"
                 "<NewProtocol>TCP</NewProtocol>" % EXT_PORT)
        code, resp = soap(ctrl, svc, "GetSpecificPortMappingEntry", vargs)
        if code == 200 and str(INT_PORT) in resp:
            print("VERIFY: mapping confirmed on router")
        else:
            print("VERIFY: could not confirm (HTTP %d)" % code)
        sys.exit(0)

    print("No usable IGD control endpoint found.")
    sys.exit(2)


if __name__ == "__main__":
    main()
