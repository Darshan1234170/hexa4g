# start_tunnel.ps1 - open a free pinggy.io TCP tunnel (no account) exposing the
# local Hexa4G relay drone port (5701) on a public address, detached, output
# logged to tunnel.log so the assigned public host:port can be read.
# Note: anonymous pinggy sessions last ~60 minutes; rerun to get a new address.
$log = "C:\Users\ACER\Hexa4G\tunnel.log"
$errlog = "C:\Users\ACER\Hexa4G\tunnel_err.log"
Remove-Item $log, $errlog -ErrorAction SilentlyContinue

Start-Process -FilePath "C:\Windows\System32\OpenSSH\ssh.exe" `
  -ArgumentList @(
    "-p", "443",
    "-o", "StrictHostKeyChecking=accept-new",
    "-o", "ServerAliveInterval=30",
    "-o", "ExitOnForwardFailure=yes",
    "-R", "0:localhost:5701",
    "tcp@a.pinggy.io"
  ) `
  -WindowStyle Hidden `
  -RedirectStandardOutput $log `
  -RedirectStandardError $errlog

Write-Host "Pinggy tunnel starting. Public tcp address appears in $log within ~15 s."
