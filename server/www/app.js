/*
 * HEXA4G Ground Station - dashboard client
 * Vanilla JS, no frameworks. ASCII only.
 *
 * Consumes the relay's WebSocket at /ws:
 *   {"type":"state", ...}       -> full snapshot at 5 Hz (see relay contract)
 *   {"type":"statustext", ...}  -> pushed immediately on STATUSTEXT
 *
 * Targets the DOM IDs contracted with the page (index.html / style.css):
 *   link-badge mode-badge armed-badge hud alt speed climb throttle
 *   heading-tile map bat-v bat-a bat-pct gps1-fix gps1-sats gps1-hdop
 *   gps2-fix gps2-sats gps2-hdop pkt-rate bytes-down bytes-up mp-clients
 *   lat lon msg-log
 * Every field is null-safe: anything can be null before the first fix.
 */

(function () {
  "use strict";

  /* ------------------------------------------------------------------ */
  /* Configuration                                                       */
  /* ------------------------------------------------------------------ */

  var WS_RETRY_MS = 1000;     // auto-reconnect interval
  var TRAIL_MAX = 2000;       // breadcrumb polyline point cap
  var MSG_MAX = 200;          // msg-log row cap
  var MAP_CENTER = [27.7172, 85.3240];
  var MAP_ZOOM = 16;
  var TILE_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png";
  var TILE_ATTR = "(c) OpenStreetMap contributors";

  // HUD palette (theme is committed dark; hairlines are --ink white)
  var HUD_SKY = "#2b4d6f";
  var HUD_GROUND = "#3d2f1f";
  var HUD_LINE = "#ffffff";
  var HUD_MUTED = "#898781";

  // MAVLink STATUSTEXT severities (0..7)
  var SEV_NAMES = ["EMERG", "ALERT", "CRIT", "ERROR", "WARN", "NOTICE", "INFO", "DEBUG"];

  /* ------------------------------------------------------------------ */
  /* Small helpers                                                       */
  /* ------------------------------------------------------------------ */

  function $(id) { return document.getElementById(id); }

  function setText(id, str) {
    var el = $(id);
    if (el) { el.textContent = str; }
  }

  // Null-safe fixed-point formatter: null/undefined/NaN -> "--"
  function fmtNum(v, digits) {
    if (v === null || v === undefined || (typeof v === "number" && isNaN(v))) {
      return "--";
    }
    return Number(v).toFixed(digits);
  }

  function fmtInt(v) {
    if (v === null || v === undefined || (typeof v === "number" && isNaN(v))) {
      return "--";
    }
    return String(Math.round(Number(v)));
  }

  function fmtBytes(n) {
    if (n === null || n === undefined) { return "--"; }
    if (n < 1024) { return n + " B"; }
    if (n < 1048576) { return (n / 1024).toFixed(1) + " KB"; }
    if (n < 1073741824) { return (n / 1048576).toFixed(2) + " MB"; }
    return (n / 1073741824).toFixed(2) + " GB";
  }

  function pad2(n) { return (n < 10 ? "0" : "") + n; }

  function fmtClock(unixTs) {
    var d = unixTs ? new Date(unixTs * 1000) : new Date();
    return pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
  }

  // Series color comes from the page's design tokens; fall back to the
  // documented value if the stylesheet has not resolved yet.
  function cssVar(name, fallback) {
    try {
      var v = getComputedStyle(document.documentElement).getPropertyValue(name);
      v = (v || "").trim();
      return v || fallback;
    } catch (e) {
      return fallback;
    }
  }

  /* ------------------------------------------------------------------ */
  /* Badges (dot + label; color never carries state alone)               */
  /* ------------------------------------------------------------------ */

  // Refresh a badge. Per the page contract the dot is the CSS ::before
  // pseudo-element and its color comes from a state class on the badge;
  // the text stays in the foreground ink per design rules. dotColor is a
  // status token ("var(--good)" etc.) mapped to the matching class.
  function setBadge(id, dotColor, text) {
    var el = $(id);
    if (!el) { return; }
    var cls = "";
    if (dotColor.indexOf("--good") !== -1) { cls = "good"; }
    else if (dotColor.indexOf("--warn") !== -1) { cls = "warn"; }
    else if (dotColor.indexOf("--serious") !== -1) { cls = "serious"; }
    else if (dotColor.indexOf("--critical") !== -1) { cls = "critical"; }
    el.className = "badge" + (cls ? " " + cls : "");
    el.textContent = text;
  }

  /* ------------------------------------------------------------------ */
  /* Leaflet map, drone marker, breadcrumb trail                         */
  /* ------------------------------------------------------------------ */

  var map = null;
  var marker = null;        // L.Marker with divIcon SVG arrow
  var markerRotEl = null;   // inner element rotated by heading
  var trail = null;         // L.Polyline breadcrumb
  var trailPts = [];        // [[lat,lon], ...] capped at TRAIL_MAX
  var autoPan = true;
  var autoPanBtn = null;
  var seriesColor = "#3987e5";

  // Inline SVG arrow (points north at 0 deg). No image assets.
  function droneIconHtml() {
    var svg =
      '<svg xmlns="http://www.w3.org/2000/svg" width="34" height="34" viewBox="0 0 34 34">' +
      '<path d="M17 3 L26 28 L17 22 L8 28 Z" fill="' + seriesColor + '"' +
      ' stroke="#ffffff" stroke-width="1.5" stroke-linejoin="round"/>' +
      "</svg>";
    // Wrapper div is what we rotate; Leaflet owns the outer icon element's
    // transform (translate3d positioning), so rotation must live one level in.
    return '<div class="drone-rot" style="width:34px;height:34px;' +
      'transform-origin:50% 50%;will-change:transform;">' + svg + "</div>";
  }

  function setAutoPan(on) {
    autoPan = on;
    if (autoPanBtn) {
      autoPanBtn.textContent = on ? "AUTO-PAN ON" : "AUTO-PAN OFF";
      autoPanBtn.style.color = on ? "#ffffff" : "#898781";
    }
  }

  function initMap() {
    if (typeof L === "undefined" || !$("map")) { return; }

    seriesColor = cssVar("--series-1", "#3987e5");

    map = L.map("map", { zoomControl: true }).setView(MAP_CENTER, MAP_ZOOM);
    L.tileLayer(TILE_URL, { maxZoom: 19, attribution: TILE_ATTR }).addTo(map);

    trail = L.polyline([], {
      color: seriesColor,
      weight: 3,
      opacity: 0.85,
      interactive: false
    }).addTo(map);

    // Auto-pan toggle as a Leaflet control (top-left, under zoom buttons).
    var PanControl = L.Control.extend({
      options: { position: "topleft" },
      onAdd: function () {
        var btn = L.DomUtil.create("button", "autopan-btn");
        btn.type = "button";
        btn.style.cssText =
          "background:#1a1a19;border:1px solid rgba(255,255,255,0.10);" +
          "border-radius:6px;padding:4px 10px;cursor:pointer;" +
          "font:11px system-ui,sans-serif;letter-spacing:0.04em;";
        autoPanBtn = btn;
        setAutoPan(autoPan);
        L.DomEvent.disableClickPropagation(btn);
        L.DomEvent.on(btn, "click", function () { setAutoPan(!autoPan); });
        return btn;
      }
    });
    map.addControl(new PanControl());

    // Manual drag means the user wants to look elsewhere: stop following.
    map.on("dragstart", function () { setAutoPan(false); });
  }

  function ensureMarker(latlng) {
    if (marker || !map) { return; }
    var icon = L.divIcon({
      className: "drone-icon",  // custom class avoids leaflet-div-icon's white box styling
      html: droneIconHtml(),
      iconSize: [34, 34],
      iconAnchor: [17, 17]
    });
    marker = L.marker(latlng, { icon: icon, interactive: false }).addTo(map);
  }

  function updateMap(pos, headingDeg) {
    if (!map || !pos || pos.lat === null || pos.lat === undefined) { return; }
    var ll = [pos.lat, pos.lon];

    ensureMarker(ll);
    marker.setLatLng(ll);

    // Rotate the inner wrapper, not the Leaflet icon element itself.
    if (!markerRotEl && marker.getElement()) {
      markerRotEl = marker.getElement().querySelector(".drone-rot");
    }
    if (markerRotEl && headingDeg !== null && headingDeg !== undefined) {
      markerRotEl.style.transform = "rotate(" + headingDeg + "deg)";
    }

    // Breadcrumb: skip exact duplicates so a parked drone does not churn
    // the cap; then enforce TRAIL_MAX.
    var last = trailPts.length ? trailPts[trailPts.length - 1] : null;
    if (!last || last[0] !== ll[0] || last[1] !== ll[1]) {
      trailPts.push(ll);
      if (trailPts.length > TRAIL_MAX) {
        trailPts.splice(0, trailPts.length - TRAIL_MAX);
      }
      trail.setLatLngs(trailPts);
    }

    if (autoPan) {
      map.panTo(ll, { animate: false });
    }
  }

  /* ------------------------------------------------------------------ */
  /* HUD - canvas artificial horizon                                     */
  /* ------------------------------------------------------------------ */

  var lastAtt = null;

  function drawHud(att) {
    var cv = $("hud");
    if (!cv || !cv.getContext) { return; }
    var rect = cv.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) { return; }

    // Keep the backing store matched to CSS size * devicePixelRatio so
    // the 2 px hairlines stay crisp on HiDPI displays.
    var dpr = window.devicePixelRatio || 1;
    var W = Math.round(rect.width);
    var H = Math.round(rect.height);
    if (cv.width !== W * dpr || cv.height !== H * dpr) {
      cv.width = W * dpr;
      cv.height = H * dpr;
    }

    var ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);

    var rollDeg = att ? att.roll : 0;
    var pitchDeg = att ? att.pitch : 0;
    var roll = rollDeg * Math.PI / 180;
    var cx = W / 2;
    var cy = H / 2;
    var ppd = H / 50;                       // pixels per degree of pitch
    var R = Math.sqrt(W * W + H * H);       // covers any rotation

    ctx.save();
    ctx.beginPath();
    ctx.rect(0, 0, W, H);
    ctx.clip();

    /* --- rotating world (sky/ground, horizon, pitch ladder) --- */
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-roll);                      // roll right -> horizon tilts left
    var hy = pitchDeg * ppd;                // pitch up -> horizon moves down

    ctx.fillStyle = HUD_SKY;
    ctx.fillRect(-R, hy - 2 * R, 2 * R, 2 * R);
    ctx.fillStyle = HUD_GROUND;
    ctx.fillRect(-R, hy, 2 * R, 2 * R);

    // Horizon line (2 px hairline)
    ctx.strokeStyle = HUD_LINE;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-R, hy);
    ctx.lineTo(R, hy);
    ctx.stroke();

    // Pitch ladder every 10 deg with numeric labels on both ends
    ctx.font = "10px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    var halfW = 22;
    for (var p = -90; p <= 90; p += 10) {
      if (p === 0) { continue; }
      var y = (pitchDeg - p) * ppd;
      ctx.beginPath();
      ctx.moveTo(-halfW, y);
      ctx.lineTo(halfW, y);
      ctx.stroke();
      ctx.fillStyle = HUD_LINE;
      ctx.fillText(String(Math.abs(p)), -halfW - 14, y);
      ctx.fillText(String(Math.abs(p)), halfW + 14, y);
    }

    // Moving roll pointer ("sky pointer"): drawn in the rotated frame so
    // it swings along the arc opposite the bank, per convention.
    var arcR = Math.min(W, H) * 0.40;
    ctx.beginPath();
    ctx.moveTo(0, -arcR + 2);
    ctx.lineTo(-6, -arcR + 14);
    ctx.lineTo(6, -arcR + 14);
    ctx.closePath();
    ctx.fillStyle = HUD_LINE;
    ctx.fill();
    ctx.restore();

    /* --- fixed overlay (roll scale, reference triangle, reticle) --- */

    // Roll scale tick marks, fixed to the instrument
    var ticks = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60];
    ctx.strokeStyle = HUD_LINE;
    ctx.lineWidth = 2;
    for (var i = 0; i < ticks.length; i++) {
      var a = (ticks[i] - 90) * Math.PI / 180; // -90 deg = straight up
      var len = (ticks[i] % 30 === 0) ? 10 : 6;
      var arcR2 = Math.min(W, H) * 0.40;
      var x1 = cx + Math.cos(a) * arcR2;
      var y1 = cy + Math.sin(a) * arcR2;
      var x2 = cx + Math.cos(a) * (arcR2 + len);
      var y2 = cy + Math.sin(a) * (arcR2 + len);
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
    }

    // Fixed zero-roll reference triangle at 12 o'clock, pointing down
    var refR = Math.min(W, H) * 0.40 + 4;
    ctx.beginPath();
    ctx.moveTo(cx, cy - refR + 2);
    ctx.lineTo(cx - 6, cy - refR - 10);
    ctx.lineTo(cx + 6, cy - refR - 10);
    ctx.closePath();
    ctx.fillStyle = HUD_LINE;
    ctx.fill();

    // Aircraft reference symbol: wings + center dot (2 px hairlines)
    ctx.strokeStyle = HUD_LINE;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx - 42, cy);
    ctx.lineTo(cx - 16, cy);
    ctx.lineTo(cx - 10, cy + 7);
    ctx.moveTo(cx + 42, cy);
    ctx.lineTo(cx + 16, cy);
    ctx.lineTo(cx + 10, cy + 7);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = HUD_LINE;
    ctx.fill();

    // No attitude yet: dim the instrument and say so in words
    if (!att) {
      ctx.fillStyle = "rgba(13,13,13,0.55)";
      ctx.fillRect(0, 0, W, H);
      ctx.fillStyle = HUD_MUTED;
      ctx.font = "12px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("NO ATTITUDE DATA", cx, cy);
    }

    ctx.restore();
  }

  /* ------------------------------------------------------------------ */
  /* Message log (STATUSTEXT)                                            */
  /* ------------------------------------------------------------------ */

  function sevInfo(sev) {
    var s = (sev === null || sev === undefined) ? 6 : sev;
    var label = SEV_NAMES[s] || ("SEV" + s);
    if (s <= 3) { return { label: label, color: "var(--critical)", cls: "sev-critical" }; }
    if (s <= 5) { return { label: label, color: "var(--warn)", cls: "sev-warn" }; }
    return { label: label, color: "var(--muted)", cls: "sev-muted" };
  }

  function addStatusText(msg) {
    var log = $("msg-log");
    if (!log) { return; }
    var si = sevInfo(msg.severity);

    var row = document.createElement("div");
    row.className = "msg-row " + si.cls;
    // Severity is carried by the left border color + the label chip; the
    // message text itself stays in secondary ink per design rules.
    row.style.borderLeft = "3px solid " + si.color;
    row.style.color = "var(--ink-2)";
    row.style.padding = "2px 8px";

    var ts = document.createElement("span");
    ts.className = "msg-ts";
    ts.style.fontVariantNumeric = "tabular-nums";
    ts.style.marginRight = "8px";
    ts.style.color = "var(--muted)";
    ts.textContent = fmtClock(msg.ts);

    var chip = document.createElement("span");
    chip.className = "msg-chip";        // styled by style.css, border color
    chip.textContent = si.label;        // comes from the row's sev-* class

    var txt = document.createElement("span");
    txt.className = "msg-text";
    txt.textContent = msg.text || "";

    row.appendChild(ts);
    row.appendChild(chip);
    row.appendChild(txt);

    // Newest on top, capped at MSG_MAX rows
    log.insertBefore(row, log.firstChild);
    while (log.children.length > MSG_MAX) {
      log.removeChild(log.lastChild);
    }
  }

  /* ------------------------------------------------------------------ */
  /* State application                                                   */
  /* ------------------------------------------------------------------ */

  var wsUp = false;
  var lastLink = null;

  function updateLinkBadge() {
    if (!wsUp) {
      setBadge("link-badge", "var(--critical)", "DISCONNECTED");
      return;
    }
    if (lastLink && lastLink.drone) {
      var hb = (lastLink.hb_age_s === null || lastLink.hb_age_s === undefined)
        ? "" : "  hb " + lastLink.hb_age_s.toFixed(1) + "s";
      setBadge("link-badge", "var(--good)", "CONNECTED" + hb);
    } else {
      setBadge("link-badge", "var(--warn)", "DISCONNECTED (no drone)");
    }
  }

  function applyState(s) {
    /* link */
    lastLink = s.link || null;
    updateLinkBadge();
    if (s.link) {
      setText("pkt-rate", (s.link.pkt_hz !== null && s.link.pkt_hz !== undefined)
        ? s.link.pkt_hz.toFixed(1) + " Hz" : "--");
      setText("bytes-down", fmtBytes(s.link.bytes_down));
      setText("bytes-up", fmtBytes(s.link.bytes_up));
      setText("mp-clients", fmtInt(s.link.mp_clients));
    }

    /* mode + armed */
    var mode = s.mode || {};
    setText("mode-badge", mode.name || "--");
    if (mode.armed) {
      setBadge("armed-badge", "var(--critical)", "ARMED");
    } else {
      setBadge("armed-badge", "var(--muted)", "DISARMED");
    }

    /* attitude -> HUD */
    if (s.att) {
      lastAtt = s.att;
      drawHud(s.att);
    } else {
      drawHud(lastAtt); // keeps NO DATA overlay when never seen
    }

    /* VFR HUD tiles */
    var vfr = s.vfr;
    setText("alt", vfr ? fmtNum(vfr.alt, 1) : "--");
    setText("speed", vfr ? fmtNum(vfr.groundspeed, 1) : "--");
    setText("climb", vfr ? fmtNum(vfr.climb, 1) : "--");
    setText("throttle", vfr ? fmtInt(vfr.throttle) : "--");

    /* heading: prefer VFR_HUD, then GLOBAL_POSITION_INT, then yaw */
    var hdg = null;
    if (vfr && vfr.heading !== null && vfr.heading !== undefined) {
      hdg = vfr.heading;
    } else if (s.pos && s.pos.heading !== null && s.pos.heading !== undefined) {
      hdg = s.pos.heading;
    } else if (s.att) {
      hdg = ((s.att.yaw % 360) + 360) % 360;
    }
    setText("heading-tile", hdg === null ? "--" : fmtInt(hdg));

    /* position + map */
    if (s.pos) {
      setText("lat", fmtNum(s.pos.lat, 7));
      setText("lon", fmtNum(s.pos.lon, 7));
      updateMap(s.pos, hdg);
    } else {
      setText("lat", "--");
      setText("lon", "--");
    }

    /* battery */
    var bat = s.bat;
    setText("bat-v", bat ? fmtNum(bat.voltage, 2) : "--");
    setText("bat-a", bat ? fmtNum(bat.current, 1) : "--");
    setText("bat-pct", bat ? fmtInt(bat.remaining) : "--");

    /* GPS 1 + 2 */
    var gps = s.gps || [null, null];
    for (var i = 0; i < 2; i++) {
      var g = gps[i];
      var pfx = "gps" + (i + 1);
      setText(pfx + "-fix", g ? (g.fix_str || "--") : "--");
      setText(pfx + "-sats", g ? fmtInt(g.sats) : "--");
      setText(pfx + "-hdop", g ? fmtNum(g.hdop, 2) : "--");
    }
  }

  /* ------------------------------------------------------------------ */
  /* WebSocket with auto-reconnect                                       */
  /* ------------------------------------------------------------------ */

  var ws = null;
  var reconnectPending = false;

  function scheduleReconnect() {
    if (reconnectPending) { return; }
    reconnectPending = true;
    setTimeout(function () {
      reconnectPending = false;
      connect();
    }, WS_RETRY_MS);
  }

  function connect() {
    var proto = (location.protocol === "https:") ? "wss://" : "ws://";
    try {
      ws = new WebSocket(proto + location.host + "/ws");
    } catch (e) {
      scheduleReconnect();
      return;
    }

    ws.onopen = function () {
      wsUp = true;
      updateLinkBadge();
    };

    ws.onmessage = function (ev) {
      var msg;
      try {
        msg = JSON.parse(ev.data);
      } catch (e) {
        return; // ignore malformed frames
      }
      if (msg.type === "state") {
        applyState(msg);
      } else if (msg.type === "statustext") {
        addStatusText(msg);
      }
    };

    ws.onclose = function () {
      wsUp = false;
      updateLinkBadge();
      scheduleReconnect();
    };

    ws.onerror = function () {
      try { ws.close(); } catch (e) { /* ignore */ }
    };
  }

  /* ------------------------------------------------------------------ */
  /* Init                                                                */
  /* ------------------------------------------------------------------ */

  function init() {
    initMap();
    drawHud(null);                 // paint the instrument before data
    updateLinkBadge();             // starts as DISCONNECTED
    setBadge("armed-badge", "var(--muted)", "DISARMED");
    window.addEventListener("resize", function () { drawHud(lastAtt); });

    // Prefill from the REST snapshot so the page is populated even before
    // the first 5 Hz WebSocket frame lands.
    try {
      fetch("/api/state").then(function (r) {
        return r.ok ? r.json() : null;
      }).then(function (s) {
        if (s && s.type === "state" && !wsUp) { applyState(s); }
      }).catch(function () { /* relay not up yet; ws retry covers it */ });
    } catch (e) { /* very old browser: ws alone is fine */ }

    connect();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
