# QcProbe: Windows 10 Wi-Fi driver for the Qualcomm NCM865 / WCN7850

Qualcomm's NCM865 (WCN7850, Wi-Fi 7) card ships on many current motherboards, such as the MSI PRO X870E-P WIFI. Its official Windows driver supports Windows 11 only, so on Windows 10 the Wi-Fi side shows up as an unknown device. QcProbe is an unofficial, community-written Windows 10 driver for it. It plugs into Windows' own Wi-Fi framework (WDI), so the normal Wi-Fi menu, saved networks and passwords all work as usual.

**Unofficial and unsupported.** Not affiliated with Qualcomm, Microsoft or any board maker. It is test-signed, so Windows has to run in test-signing mode (see Install). Use at your own risk.

## Hardware

- PCI ID `PCI\VEN_17CB&DEV_1107`: Qualcomm WCN785x / NCM865, the Wi-Fi function.
- Bluetooth on the same card is a separate USB device. Windows 10's own Bluetooth driver handles it; QcProbe doesn't touch it.
- Tested on: MSI PRO X870E-P WIFI (subsystem `E0F7105B`), Windows 10 Pro 22H2 x64.

## What works

- Scanning and connecting through the normal Windows Wi-Fi UI. Windows keeps the network list and passwords, so changing your router's name or password works as with any adapter.
- WPA2-Personal, and WPA2/WPA3 mixed ("transition") networks, which connect using WPA2.
- 5 GHz: Wi-Fi 6 (802.11ax) at 80 MHz with 2 streams, 1201 Mbps link rate. Falls back to Wi-Fi 5 (802.11ac) when the router doesn't support Wi-Fi 6.
- Speed measured on a 1 Gbps line: about 650-680 Mbps down and 530-540 Mbps up (speedtest.net / fast.com).
- Sleep and resume: the adapter is rebuilt on wake and reconnects about 13 s later.
- Disconnect/reconnect, and Windows' connection statistics.

## Not supported (yet)

- WPA3-only networks (SAE authentication), 6 GHz, 160 MHz channels, Wi-Fi 7 features.
- Mobile hotspot / Wi-Fi Direct, wake-on-wireless.
- Windows labels the connection "802.11ac" even when it runs as Wi-Fi 6. This is cosmetic; the link-speed figure is correct.

## Install

1. **Turn off Secure Boot** in your BIOS/UEFI. Test-signed drivers can't load while it's on.
2. **Turn on test signing.** In an admin Command Prompt, run `bcdedit /set testsigning on`, then reboot. Windows shows a "Test Mode" watermark in the corner.
3. **Get the firmware.** In an admin PowerShell, in this folder, run
   `powershell -ExecutionPolicy Bypass -File .\Get-Firmware.ps1`.
   It downloads three files from the official linux-firmware repository on kernel.org into `C:\QcProbe\fw\`:
   - `ath12k/WCN7850/hw2.0/ncm865/amss.bin`
   - `ath12k/WCN7850/hw2.0/ncm865/m3.bin`
   - `ath12k/WCN7850/hw2.0/board-2.bin`
4. **Install the driver.** In an admin PowerShell, in this folder, run
   `pnputil /add-driver .\release\QcProbe.inf /install`.
   Windows asks whether to install software from an unverified publisher; choose Install. The adapter then appears under Network adapters as "QcProbe Wi-Fi - Qualcomm WCN785x (WDI)".

## Uninstall

Device Manager → Network adapters → QcProbe Wi-Fi → Uninstall device → tick "Delete the driver software for this device".

## Troubleshooting

- **Log:** the driver writes `C:\QcProbe\probe.log`. Past 8 MB it moves to `probe.old.log`.
- **Adapter missing, or Code 45 after a crash or forced power-off.** The card's Wi-Fi part can stay stuck while the PSU keeps supplying standby power. Shut down, switch the PSU off (or unplug it) for 30-60 s, then boot. Enabling "ErP Ready" in the BIOS makes a normal shutdown cut that power.

## Building from source

- Requirements: Visual Studio 2022 or newer with the "Desktop development with C++" workload, the Windows SDK, and the matching Windows Driver Kit (WDK).
- Build `src\QcProbe.vcxproj` as Release | x64. MSBuild example:
  `MSBuild QcProbe.vcxproj /p:Configuration=Release /p:Platform=x64 /p:EnableInfVerif=false /p:ApiValidator_Enable=false`
- Visual Studio test-signs the package with your own WDK test certificate.

## How it was made

The hardware programming follows the Linux ath12k driver (`drivers/net/wireless/ath/ath12k`). This covers MHI/QMI firmware boot, WMI commands, and the HAL/data-path rings for TX/RX, block-ack reorder and HE peer setup.

The Windows side follows Microsoft's WDI (Wi-Fi Driver Interface) documentation and the WDK's WDI TLV generator/parser. WDI framework behaviour that the documentation leaves out (TX frame completion, firmware-stall recovery) was confirmed against Microsoft's public symbols for `wdiwifi.sys`.

## License

BSD-3-Clause-Clear (see `LICENSE`), the same license as the Linux ath12k driver it's based on. The firmware isn't included; it belongs to Qualcomm and is distributed under its own license in linux-firmware.
