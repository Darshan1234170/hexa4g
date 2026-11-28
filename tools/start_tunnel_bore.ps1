# start_tunnel_bore.ps1 - clean up any stuck tunnel ssh, fetch bore.exe (github
# ekzhang/bore, no account needed), and expose local relay port 5701 via
# bore.pub. Assigned public port lands in tunnel.log.
$ErrorActionPreference = "Continue"
$tools = "C:\Users\ACER\Hexa4G\tools"
$bore = Join-Path $tools "bore.exe"
$log = "C:\Users\ACER\Hexa4G\tunnel.log"
$errlog = "C:\Users\ACER\Hexa4G\tunnel_err.log"

# 1. Kill stuck pinggy/serveo ssh sessions from earlier attempts
Get-CimInstance Win32_Process -Filter "Name = 'ssh.exe'" | Where-Object {
    $_.CommandLine -match "pinggy|serveo"
} | ForEach-Object {
    Write-Host "Stopping stuck tunnel ssh (pid $($_.ProcessId))"
    Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue
}

# 2. Download bore if not present
if (-not (Test-Path $bore)) {
    Write-Host "Downloading bore..."
    $api = Invoke-RestMethod "https://api.github.com/repos/ekzhang/bore/releases/latest"
    $asset = $api.assets | Where-Object { $_.name -match "windows-msvc\.zip$" } | Select-Object -First 1
    if (-not $asset) { Write-Host "ERROR: no windows asset found"; exit 1 }
    $zip = Join-Path $env:TEMP "bore.zip"
    Invoke-WebRequest $asset.browser_download_url -OutFile $zip
    Expand-Archive $zip -DestinationPath $tools -Force
    if (-not (Test-Path $bore)) {
        # some releases nest the exe in a folder; find and move it
        $found = Get-ChildItem $tools -Recurse -Filter "bore.exe" | Select-Object -First 1
        if ($found) { Move-Item $found.FullName $bore -Force }
    }
}
if (-not (Test-Path $bore)) { Write-Host "ERROR: bore.exe not available"; exit 1 }
Write-Host "bore.exe ready: $bore"

# 3. Start the tunnel, logging the assigned public port
Remove-Item $log, $errlog -ErrorAction SilentlyContinue
Start-Process -FilePath $bore `
  -ArgumentList @("local", "5701", "--to", "bore.pub") `
  -WindowStyle Hidden `
  -RedirectStandardOutput $log `
  -RedirectStandardError $errlog

Write-Host "bore tunnel starting. Public address appears in $log within ~10 s."
