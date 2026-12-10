# Downloads the Qualcomm WCN7850 / NCM865 firmware QcProbe needs from the official linux-firmware
# repository (kernel.org) into C:\QcProbe\fw. Run from an admin PowerShell:
#   powershell -ExecutionPolicy Bypass -File .\Get-Firmware.ps1
# The firmware is Qualcomm's, redistributable under LICENSE.qcom / LICENSE.QualcommAtheros_ath10k in linux-firmware.

$ErrorActionPreference = 'Stop'
$base = 'https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git/plain/ath12k/WCN7850/hw2.0'
$files = @{
    'amss.bin'    = "$base/ncm865/amss.bin"
    'm3.bin'      = "$base/ncm865/m3.bin"
    'board-2.bin' = "$base/board-2.bin"
}
$dir = 'C:\QcProbe\fw'
New-Item -ItemType Directory -Force $dir | Out-Null
foreach ($name in $files.Keys) {
    Write-Host "Downloading $name ..."
    Invoke-WebRequest -UseBasicParsing -Uri $files[$name] -OutFile (Join-Path $dir $name)
}
Get-ChildItem $dir | Format-Table Name, Length
Write-Host 'Firmware ready in C:\QcProbe\fw'
