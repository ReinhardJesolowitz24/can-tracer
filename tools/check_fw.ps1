# Which firmware runs on the tracer? Compares the ELF checksum from /api/ids (fw.elf)
# with the build directories of the project. Read-only.
param([string]$Ip = $env:CT_TRACER_IP)      # IP of the tracer (shown on the display when Wi-Fi is on)
if (-not $Ip) { Write-Host "Usage: check_fw.ps1 -Ip <IP of the tracer>  (or environment variable CT_TRACER_IP)"; exit 2 }
$proj = Split-Path $PSScriptRoot -Parent
try { $fw = (Invoke-RestMethod "http://$Ip/api/ids" -TimeoutSec 10).fw }
catch { Write-Host "Tracer not reachable ($Ip) - Wi-Fi on?" -ForegroundColor Red; exit 1 }
if (-not $fw) { Write-Host "Firmware without identification (older than 10.12.2026)" -ForegroundColor Yellow; exit 1 }
Write-Host ("Device: elf={0}  sdt={1}  rom_patch={2}  idf={3}  build={4}" -f $fw.elf, $fw.sdt, $fw.rom_patch, $fw.idf, $fw.build)
$match = $null
foreach ($d in Get-ChildItem $proj -Directory -Filter "build*") {
    $elf = Get-ChildItem $d.FullName -Filter "*.elf" -File -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $elf) { continue }
    $h = (Get-FileHash $elf.FullName -Algorithm SHA256).Hash.ToLower()
    $ok = $h.StartsWith($fw.elf.ToLower())
    if ($ok) { $match = $d.Name }
    Write-Host ("  {0,-12} {1}  {2}" -f $d.Name, $h.Substring(0, 16), $(if ($ok) { "<== RUNNING" } else { "" }))
}
if ($match) { Write-Host "Running on the device: $match" -ForegroundColor Green }
else { Write-Host "No match - the firmware matches none of the current build directories!" -ForegroundColor Red }
