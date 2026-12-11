# Welche Firmware laeuft auf dem Tracer? Vergleicht die ELF-Pruefsumme aus /api/ids (fw.elf)
# mit den Build-Ordnern des Projekts. Nur lesend.
param([string]$Ip = $env:CT_TRACER_IP)      # IP des Tracers (Anzeige am Display bei WLAN an)
if (-not $Ip) { Write-Host "Aufruf: fw_pruefen.ps1 -Ip <IP des Tracers>  (oder Umgebungsvariable CT_TRACER_IP)"; exit 2 }
$proj = Split-Path $PSScriptRoot -Parent
try { $fw = (Invoke-RestMethod "http://$Ip/api/ids" -TimeoutSec 10).fw }
catch { Write-Host "Tracer nicht erreichbar ($Ip) - WLAN an?" -ForegroundColor Red; exit 1 }
if (-not $fw) { Write-Host "Firmware ohne Kennung (aelter als 10.12.2026)" -ForegroundColor Yellow; exit 1 }
Write-Host ("Geraet: elf={0}  sdt={1}  rom_patch={2}  idf={3}  build={4}" -f $fw.elf, $fw.sdt, $fw.rom_patch, $fw.idf, $fw.build)
$treffer = $null
foreach ($d in Get-ChildItem $proj -Directory -Filter "build*") {
    $elf = Get-ChildItem $d.FullName -Filter "*.elf" -File -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $elf) { continue }
    $h = (Get-FileHash $elf.FullName -Algorithm SHA256).Hash.ToLower()
    $ok = $h.StartsWith($fw.elf.ToLower())
    if ($ok) { $treffer = $d.Name }
    Write-Host ("  {0,-12} {1}  {2}" -f $d.Name, $h.Substring(0, 16), $(if ($ok) { "<== LAEUFT" } else { "" }))
}
if ($treffer) { Write-Host "Auf dem Geraet laeuft: $treffer" -ForegroundColor Green }
else { Write-Host "Keine Uebereinstimmung - Firmware passt zu keinem aktuellen Build-Ordner!" -ForegroundColor Red }
