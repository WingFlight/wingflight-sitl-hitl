# Shared paths for the SITL scripts. Dot-source it: . "$PSScriptRoot\..\sitl\common.ps1"
#
# Everything generated (checkouts, venv, logs, eeprom.bin) lives under work/,
# which is gitignored. Override a location with the matching environment
# variable to use an existing checkout instead.

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$WorkDir = Join-Path $RepoRoot "work"

$FirmwareDir = $(if ($env:WINGFLIGHT_FIRMWARE_DIR) { $env:WINGFLIGHT_FIRMWARE_DIR } else { Join-Path $WorkDir "wingflight-firmware" })
$ConfiguratorDir = $(if ($env:WINGFLIGHT_CONFIGURATOR_DIR) { $env:WINGFLIGHT_CONFIGURATOR_DIR } else { Join-Path $WorkDir "wingflight-configurator" })

# make TARGET=SITL output. The .elf is a native Windows PE despite its extension.
$SitlExe = Join-Path $FirmwareDir "obj\main\wingflight_SITL.elf"

# SITL reads/writes eeprom.bin in its working directory. Keeping it here (not in
# obj/main) means a firmware clean or re-checkout doesn't wipe the saved config.
$RunDir = Join-Path $WorkDir "run"
$LogDir = Join-Path $WorkDir "logs"

$VenvDir = Join-Path $WorkDir "venv"
$VenvPython = Join-Path $VenvDir "Scripts\python.exe"
$Requirements = Join-Path $RepoRoot "sitl\requirements.txt"

$FlyScript = Join-Path $RepoRoot "sitl\fly.py"
$BridgeScript = Join-Path $RepoRoot "sitl\jsbsim_bridge.py"
$JoystickScript = Join-Path $RepoRoot "sitl\joystick_rc.py"

$FgAircraftDir = Join-Path $RepoRoot "models\flightgear\Aircraft"
$FgDownloadDir = Join-Path $WorkDir "flightgear-aircraft"

foreach ($d in @($WorkDir, $RunDir, $LogDir)) {
    if (-not (Test-Path $d)) { New-Item -ItemType Directory -Force $d | Out-Null }
}

function Initialize-SitlEeprom {
    # On a missing eeprom.bin, SITL's first boot writes the default config and
    # exits. Do that boot here so callers always start against a valid config.
    if (Test-Path (Join-Path $RunDir "eeprom.bin")) { return }
    Write-Host "[sitl] No eeprom.bin yet - first boot writes defaults and exits ..."
    $p = Start-Process -FilePath $SitlExe -WorkingDirectory $RunDir -WindowStyle Hidden -PassThru `
        -RedirectStandardOutput (Join-Path $LogDir "sitl_firstboot_stdout.log") `
        -RedirectStandardError (Join-Path $LogDir "sitl_firstboot_stderr.log")
    if (-not $p.WaitForExit(20000)) {
        Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue
    }
    if (-not (Test-Path (Join-Path $RunDir "eeprom.bin"))) {
        throw "SITL did not create $RunDir\eeprom.bin - see $LogDir\sitl_firstboot_stderr.log"
    }
}
