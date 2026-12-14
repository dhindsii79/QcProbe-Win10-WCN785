# Downloads the Qualcomm WCN7850 / NCM865 firmware QcProbe needs from the official linux-firmware
# repository into C:\QcProbe\fw, and checks each file is real firmware. Run from an admin PowerShell:
#   powershell -ExecutionPolicy Bypass -File .\Get-Firmware.ps1
# The firmware is Qualcomm's, redistributable under LICENSE.qcom / LICENSE.QualcommAtheros_ath10k in linux-firmware.
#
# Source: the kernel-firmware project's GitLab mirror. git.kernel.org answers scripted downloads with a
# "Making sure you're not a bot!" page (about 7 KB), which is useless as firmware - so it is only a fallback,
# fetched with curl.exe, and every file is checked before it is kept.

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'      # the progress bar makes Invoke-WebRequest very slow on PowerShell 5.1
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

$mirrors = @(
    'https://gitlab.com/kernel-firmware/linux-firmware/-/raw/main/ath12k/WCN7850/hw2.0',
    'https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git/plain/ath12k/WCN7850/hw2.0'
)
# name, path in the repo, minimum size, expected first bytes
$files = @(
    @{ Name = 'amss.bin';    Path = 'ncm865/amss.bin'; Min = 4MB;   Magic = [byte[]](0x7F, 0x45, 0x4C, 0x46) },   # ELF
    @{ Name = 'm3.bin';      Path = 'ncm865/m3.bin';   Min = 200KB; Magic = [byte[]](0x7F, 0x45, 0x4C, 0x46) },   # ELF
    @{ Name = 'board-2.bin'; Path = 'board-2.bin';     Min = 1MB;   Magic = [byte[]](0x51, 0x43, 0x41, 0x2D) }    # "QCA-"
)

function Test-Fw([string]$File, $Spec) {
    if (-not (Test-Path $File)) { return $false }
    $b = [IO.File]::ReadAllBytes($File)
    if ($b.Length -lt $Spec.Min) { return $false }
    for ($i = 0; $i -lt $Spec.Magic.Length; $i++) { if ($b[$i] -ne $Spec.Magic[$i]) { return $false } }
    return $true
}

$dir = 'C:\QcProbe\fw'
New-Item -ItemType Directory -Force $dir | Out-Null
$failed = 0
foreach ($f in $files) {
    $out = Join-Path $dir $f.Name
    $tmp = "$out.download"
    $ok = $false
    foreach ($m in $mirrors) {
        Write-Host "Downloading $($f.Name) from $(([Uri]$m).Host) ..."
        try {
            if ($m -like '*git.kernel.org*') { & curl.exe -s -f -L -o $tmp "$m/$($f.Path)" }
            else { Invoke-WebRequest -UseBasicParsing -Uri "$m/$($f.Path)" -OutFile $tmp }
        } catch { Write-Host "  failed: $($_.Exception.Message)" -ForegroundColor Yellow }
        if (Test-Fw $tmp $f) { Move-Item -Force $tmp $out; $ok = $true; break }
        $len = 0; if (Test-Path $tmp) { $len = (Get-Item $tmp).Length }
        Write-Host "  not a valid firmware file ($len bytes) - trying the next source" -ForegroundColor Yellow
        Remove-Item -Force $tmp -ErrorAction SilentlyContinue
    }
    if (-not $ok) { $failed++; Write-Host "Could not get a valid $($f.Name)." -ForegroundColor Red }
}
Get-ChildItem $dir | Format-Table Name, Length
if ($failed) { Write-Host "$failed file(s) missing - the driver will not start until all three are present." -ForegroundColor Red; exit 1 }
Write-Host 'Firmware ready in C:\QcProbe\fw - all three files checked.' -ForegroundColor Green
Write-Host 'If the driver is already installed: Device Manager > the QcProbe adapter > Disable, then Enable (or restart).'
