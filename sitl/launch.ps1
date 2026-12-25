<#
.SYNOPSIS
    Launch Wingflight SITL + the JSBSim bridge (+ optionally FlightGear and a
    joystick RC source) together.

.DESCRIPTION
    Starts the SITL binary built by setup-sitl.ps1, the JSBSim bridge
    (sitl/jsbsim_bridge.py, from work/venv), and optionally FlightGear (fgfs.exe)
    as a visualization-only client of JSBSim's native FDM UDP output,
    sitl/joystick_rc.py as a live RC source and the Configurator.

    Run setup-sitl.ps1 once first; it checks out and builds everything this
    script uses. SITL runs in work/run, which holds eeprom.bin. A missing
    eeprom.bin is created automatically (first boot writes defaults and exits).

    Without an RC source, SITL has no RC input at all (its RX is FEATURE_RX_MSP),
    so the mixer holds failsafe values and nothing will "fly". Use -Joystick, or
    run sitl/joystick_rc.py / tests/sitl-rc-check.ps1 separately.

.PARAMETER Aircraft
    JSBSim aircraft model name (default: wingflight_3d_2m, the generic 2 m 12S 3D
    aerobatic model in models/jsbsim/aircraft). The repo's other models are
    wingflight_edf_jet, wingflight_stol_1m6, wingflight_trainer_1m1 (fitted to
    real flight logs) and wingflight_4d_shock (a 4D
    shockflyer with a gimballed, bidirectional motor - needs firmware with 4D
    throttle, see models/docs/shockflyer-4d-model.md). The models bundled with the
    jsbsim package (e.g. c172p) still work.

.PARAMETER Start
    "ground" (at rest on the runway: arm, then take off) or "air" (at
    -AltitudeFt / -AirspeedKts). Default: ground for wingflight_3d_2m, air
    otherwise. A crashed aircraft (resting nosed over or inverted) is put back
    to the start after 2 s.

.PARAMETER AltitudeFt / AirspeedKts
    Air start only: initial altitude (ft MSL) and calibrated airspeed (kts).
    Default per aircraft: 200 ft / 40 kts (~57 m above the runway, ~20 m/s) for
    wingflight_3d_2m, 3000 ft / 90 kts otherwise.

.PARAMETER Rate
    JSBSim step/send rate in Hz (default: 120).

.PARAMETER LatDeg / LonDeg / HeadingDeg
    Initial position and true heading. Defaults to the threshold of KSFO runway
    28R (37.6136 / -122.3572, heading 297.9 deg), so the aircraft starts over the
    runway centreline flying along it - KSFO scenery ships with FlightGear.
    JSBSim's own default is lat/lon 0/0 - open ocean with no scenery, which
    renders as a blue void in FlightGear.

.PARAMETER FgView
    FlightGear view to start in (default: 3 = Tower view, the RC pilot's eye:
    a fixed camera beside the start point that turns to follow the aircraft;
    2 = Chase view, third person behind the aircraft; 0 = cockpit,
    1 = helicopter). Cycle with V in-sim. Applied by the Edge540RC visual;
    other -FgAircraft start in cockpit view.

.PARAMETER FgRate
    How often JSBSim sends the aircraft's state to FlightGear, in Hz (default
    60, a normal screen's refresh rate; 30 made the motion visibly step).

.PARAMETER NoFgZoom
    Keep Tower view at a fixed 55 deg. By default it zooms in on a distant
    aircraft (sitl/flightgear/autozoom.xml); X / Shift+X in-sim takes over by
    hand until the next view change.

.PARAMETER Gui
    Serve the flight simulator GUI and open it in the default browser: an RC
    flying field with pilot and chase view, sound, flight data, wind and reset.
    Needs no FlightGear. See docs/gui.md.

.PARAMETER GuiPort
    HTTP port of the GUI on 127.0.0.1 (default 5770).

.PARAMETER NoBrowser
    With -Gui: don't open a browser window, just print the address.

.PARAMETER PilotAlongM / PilotSideM
    RC pilot position (the GUI's pilot view, FlightGear's Tower view) relative to the start point: metres
    along the start heading and to its right (negative = left). Default 0 / 15:
    right beside the take-off point, 15 m from the aircraft. Eye height is
    1.7 m above the scenery there.

.PARAMETER Wind
    Wind and gusts: off (default), light, moderate or strong - a mean wind of
    3 / 6 / 9 m/s at 6 m height, blowing straight down the start heading (a
    headwind for the take-off), weaker near the ground, with Dryden gusts that
    scale with it.

.PARAMETER BatteryMah / NoBattery
    Flight pack capacity (default per aircraft: 5000 mAh, 650 mAh for the 3S
    wingflight_4d_shock). The pack voltage follows its charge, so full throttle
    weakens over a flight; a crash reset gives a fresh pack. -NoBattery keeps a
    full pack all the time.

.PARAMETER GimbalLayout
    wingflight_4d_shock only: how its five servos are wired, as in the 4D setup
    guide. "linked" (default, layout A): S1/S2 ailerons, S3 elevator, S4 moves
    the rudder and the gimbal yaw together, S5 gimbal pitch. "separate"
    (layout B): one aileron servo on S1, gimbal yaw on S2, rudder on S4, gimbal
    pitch on S5.

.PARAMETER AileronServos
    How S1/S2 carry the aileron. "opposite" (default) is Wingflight's default
    mixer, S2 with the opposite sign. "same" is for a config taken from a real
    airframe whose aileron servos get the same signal (mirrored servos or a
    Y-lead); with "opposite" such a config leaves the model without ailerons,
    and the bridge warns about it.

.PARAMETER ImuNoise
    Gyro/accelerometer noise and RPM-dependent vibration fed to SITL, as a
    multiple of the built-in level (default 1; 0 = perfect sensors).

.PARAMETER BaroNoise / NoBaro
    Barometer noise, drift and airspeed-dependent static-port error, as a
    multiple of the built-in level (default 1; 0 = perfect sensor). -NoBaro
    sends no barometer at all; SITL then falls back to a noise-free pressure
    derived from the height above the start point. See docs/sensors.md.

.PARAMETER NoGps
    Don't feed GPS. By default the bridge pushes JSBSim's position, altitude
    and ground speed to SITL as MSP GPS (TCP 5762, UART2, 5 Hz), so GPS
    features and the blackbox's GPS frames work as on a real aircraft with a
    GPS. Needs SITL's config defaults (the UART2 MSP port); an older
    eeprom.bin without it just logs a retry note. See docs/sensors.md.

.PARAMETER NoFbusEsc
    Don't emulate the FrSky ESC on SITL's FBUS master port (TCP 5764). With it,
    the FC reads ESC voltage, current, RPM, consumption and temperature over
    FBUS, and its battery meter follows the simulated pack.

.PARAMETER Trim
    Trim the aircraft for steady flight at the initial conditions before running
    (otherwise it starts in an untrimmed glide).

.PARAMETER FlightGear
    Also enable JSBSim's native FDM UDP output for FlightGear and print the
    matching fgfs launch command.

.PARAMETER FgfsPath
    Path to fgfs.exe. If given (and -FlightGear is set), FlightGear is launched
    automatically instead of just printing the command to run it manually.

.PARAMETER FgAircraft
    FlightGear aircraft used as the visual (FlightGear runs no physics of its
    own). Default: Edge540RC for wingflight_3d_2m - FGAddon's Edge 540 scaled
    to 2 m span (models/flightgear/Aircraft/Edge540RC) - otherwise the JSBSim
    aircraft name. With -FlightGear, FGAddon's ZivkoEdge (Edge 540, GPL) is
    downloaded into work/flightgear-aircraft on first use.

.PARAMETER SetupFgAircraft
    Download FGAddon's ZivkoEdge even without -FlightGear. Safe to re-run.

.PARAMETER FgExtraArgs
    Extra arguments appended verbatim to the fgfs command line.

.PARAMETER FgStartupTimeoutSec
    How long to wait (seconds) for an auto-launched FlightGear to bind its
    native-FDM UDP port before starting the JSBSim bridge anyway (default 300).
    FlightGear can take ~90s+ on a first run (navcache rebuild, TerraSync
    scenery download); starting the bridge only after FlightGear is listening
    means the aircraft doesn't free-fly (and, with no RC, descend) unwatched
    during that window. Set 0 to skip waiting (old behavior).

.PARAMETER FgScenery
    FlightGear scenery path(s), ";"-separated, passed to fgfs as --fg-scenery
    and used for the ground-elevation lookup. Default: fgfs's own setting
    (read from its last fgfs.log).

.PARAMETER TerrainElevationFt
    Ground elevation (ft) for JSBSim's flat ground. Default: read from the
    FlightGear scenery at the start point with fgelev.exe (cached in
    work/fg-ground-elevation.json; delete it after a scenery update), or KSFO's
    13 ft without FlightGear.

.PARAMETER Joystick
    Also start sitl/joystick_rc.py so a USB joystick/gamepad drives RC over MSP.

.PARAMETER JoystickDevice
    With -Joystick: which device to use, as an index or a case-insensitive name
    substring (e.g. "FrSky"). Default: the device saved in the mapping file,
    else index 0. List devices with: work\venv\Scripts\python sitl\joystick_rc.py --list-joysticks

.PARAMETER Configurator
    Also start the Wingflight Configurator (desktop/NW.js build, "pnpm start" in
    the configurator checkout) in its own window. SITL serves one MSP client per
    TCP port, so the ports are split: joystick RC on 5761, bridge GPS feed on
    5762, and the Configurator on 5763 (UART3, SITL's config default). In the
    Configurator choose Manual and enter tcp://127.0.0.1:5763.

.PARAMETER Preset
    Wingflight CLI preset to apply before flying, e.g.
    models\presets\edf_jet_tvc.txt for the EDF jet's thrust vectoring. The
    preset is pushed over MSP into a throwaway SITL run, which reboots on the
    preset's `save`; the real run then starts with the new config. Settings
    persist in work\run\eeprom.bin, so this is only needed once per change.

.PARAMETER FreshEeprom
    Move work\run\eeprom.bin aside before starting, so SITL writes a fresh one
    from the firmware defaults. Needed after a change to what the SITL target
    provides rather than to a setting - the servo output count is saved config
    (servoConfig()->ioTags), so an eeprom written by a 4-servo build still has
    only four even after SITL grows to eight. The EDF jet's nozzle lives on
    S5/S6, so it needs this once. The old file is kept as eeprom.bin.bak.

.PARAMETER ReplayLog
    Replay a blackbox log instead of flying: no SITL, joystick or
    Configurator. sitl/replay_blackbox.py drives the JSBSim model with the
    log's servo and motor outputs, open loop, in real time, and with
    -FlightGear it shows in FlightGear exactly as a SITL flight does. It
    writes the model's response next to the logged one as a CSV in
    work\logs\replay. See docs/blackbox-replay.md.

.PARAMETER ReplayArgs
    With -ReplayLog: options for replay_blackbox.py, e.g.
    -ReplayArgs "--log", "9", "--from-s", "120", "--resync", "2".

.PARAMETER StopOnExit
    Stop the SITL/bridge/FlightGear/joystick/Configurator child processes when this script exits.

.EXAMPLE
    .\sitl\launch.ps1 -Trim -StopOnExit

.EXAMPLE
    # Watch log 9 of a multi-flight file replayed through the model
    .\sitl\launch.ps1 -ReplayLog bbl_logs\YAC55_all_20260923_135842.bbl -ReplayArgs "--log", "9" `
        -FlightGear -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe" -StopOnExit

.EXAMPLE
    .\sitl\launch.ps1 -FlightGear -Joystick -Trim `
        -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe" -StopOnExit

.EXAMPLE
    # Fly with the joystick while the Configurator is connected on tcp://127.0.0.1:5763
    .\sitl\launch.ps1 -Trim -Joystick -Configurator -StopOnExit
#>
param(
    [string]$Aircraft = "wingflight_3d_2m",
    [double]$Rate = 120.0,
    [Nullable[double]]$AltitudeFt = $null,
    [Nullable[double]]$AirspeedKts = $null,
    [double]$LatDeg = 37.6136,
    [double]$LonDeg = -122.3572,
    [double]$HeadingDeg = 297.9,
    [int]$FgView = 3,
    [double]$PilotAlongM = 0.0,
    [double]$PilotSideM = 15.0,
    [ValidateSet("", "ground", "air")]
    [string]$Start = "",
    [ValidateSet("off", "light", "moderate", "strong")]
    [string]$Wind = "off",
    [Nullable[double]]$BatteryMah = $null,
    [switch]$NoBattery,
    [ValidateSet("opposite", "same")]
    [string]$AileronServos = "opposite",
    [ValidateSet("", "linked", "separate")]
    [string]$GimbalLayout = "",
    [double]$ImuNoise = 1.0,
    [double]$BaroNoise = 1.0,
    [switch]$NoBaro,
    [switch]$NoGps,
    [switch]$NoFbusEsc,
    [switch]$Trim,
    [switch]$FlightGear,
    [string]$FgfsPath = "",
    [string]$FgAircraft = "",
    [switch]$SetupFgAircraft,
    [int]$FgPort = 5550,
    [double]$FgRate = 60.0,
    [switch]$NoFgZoom,
    [string[]]$FgExtraArgs = @(),
    [int]$FgStartupTimeoutSec = 300,
    [string]$FgScenery = "",
    [Nullable[double]]$TerrainElevationFt = $null,
    [switch]$Gui,
    [int]$GuiPort = 5770,
    [switch]$NoBrowser,
    [switch]$Joystick,
    [string]$JoystickDevice = "",
    [switch]$Configurator,
    [string]$Preset = "",
    [switch]$FreshEeprom,
    [string]$ReplayLog = "",
    [string[]]$ReplayArgs = @(),
    [switch]$StopOnExit
)

$ConfiguratorPort = 5763

$ErrorActionPreference = "Stop"

. (Join-Path $PSScriptRoot "common.ps1")

function Test-UdpPortInUse {
    param([int]$Port)
    # A second bridge (or a leftover SITL run) already holding 9002/9003
    # produces a confusing "no packets" symptom rather than a clear error, so
    # check up front.
    try {
        return (Get-NetUDPEndpoint -LocalPort $Port -ErrorAction Stop | Measure-Object).Count -gt 0
    } catch {
        return $false
    }
}

function Get-FgSceneryPaths {
    # FlightGear's scenery search path as fgfs itself resolved it on its last
    # run (fgfs.log lists it), so the launcher reads the same terrain fgfs
    # renders - including a download directory set in the FlightGear launcher.
    $fgHome = $(if ($env:FG_HOME) { $env:FG_HOME } else { Join-Path $env:APPDATA "flightgear.org" })
    $fgLog = Join-Path $fgHome "fgfs.log"
    $paths = @()
    if (Test-Path $fgLog) {
        $inList = $false
        foreach ($line in Get-Content $fgLog -TotalCount 2000) {
            if ($line -match "scenery-search-paths = ") { $inList = $true; continue }
            if ($inList) {
                if ($line -match "^\t(.+)$") { $paths += $Matches[1].Trim() } else { break }
            }
        }
    }
    if ($paths.Count -eq 0) {
        if ($env:FG_SCENERY) { $paths += $env:FG_SCENERY -split ";" }
        $paths += Join-Path $env:USERPROFILE "FlightGear\Downloads\TerraSync"
    }
    return @($paths | Where-Object { $_ -and (Test-Path $_) })
}

function Get-FgGroundElevationM {
    # Terrain elevation (m, FlightGear's geodetic altitude) at each named
    # point, from fgelev.exe (ships next to fgfs.exe). JSBSim's ground is a flat
    # plane at one elevation; if it doesn't match the FlightGear scenery, the
    # aircraft rests metres above (or below) the rendered runway. fgelev takes
    # ~15 s to start, so results are cached in work/. Returns $null per point
    # whose scenery tile isn't installed yet (first run downloads it).
    param([string]$FgelevPath, [string[]]$SceneryPaths, [hashtable]$Points)

    $cacheFile = Join-Path $WorkDir "fg-ground-elevation.json"
    $cache = @{}
    if (Test-Path $cacheFile) {
        (Get-Content $cacheFile -Raw | ConvertFrom-Json).PSObject.Properties | ForEach-Object { $cache[$_.Name] = [double]$_.Value }
    }
    $sceneryKey = $SceneryPaths -join ";"
    $inv = [Globalization.CultureInfo]::InvariantCulture
    $result = @{}
    $query = @()
    foreach ($name in $Points.Keys) {
        $lat, $lon = $Points[$name]
        $key = [string]::Format($inv, "{0}|{1:F6}|{2:F6}", $sceneryKey, $lat, $lon)
        if ($cache.ContainsKey($key)) { $result[$name] = $cache[$key]; continue }
        $result[$name] = $null
        # Scenery tile directory, e.g. Terrain/w130n30/w123n37 for 37.6 / -122.4.
        $lonI = [int][math]::Floor($lon); $latI = [int][math]::Floor($lat)
        $fmt = { param($lo, $la) "{0}{1:D3}{2}{3:D2}" -f $(if ($lo -lt 0) { "w" } else { "e" }), [math]::Abs($lo), $(if ($la -lt 0) { "s" } else { "n" }), [math]::Abs($la) }
        $tileDir = Join-Path (& $fmt ([int][math]::Floor($lonI / 10.0) * 10) ([int][math]::Floor($latI / 10.0) * 10)) (& $fmt $lonI $latI)
        if ($SceneryPaths | Where-Object { Test-Path (Join-Path $_ "Terrain\$tileDir") }) {
            $query += [pscustomobject]@{ Name = $name; Key = $key; Line = [string]::Format($inv, "{0} {1:F7} {2:F7}", $name, $lon, $lat) }
        }
    }
    if ($query.Count -eq 0) { return $result }

    Write-Host "[launch] Reading the FlightGear ground elevation with fgelev (once per start point, ~15 s) ..."
    $inFile = Join-Path $LogDir "fgelev_in.txt"
    $outFile = Join-Path $LogDir "fgelev_out.txt"
    Set-Content -Path $inFile -Value ($query.Line -join "`n") -Encoding ascii
    $p = Start-Process -FilePath $FgelevPath -ArgumentList @("--fg-scenery", "`"$sceneryKey`"") -NoNewWindow -PassThru `
        -RedirectStandardInput $inFile -RedirectStandardOutput $outFile -RedirectStandardError (Join-Path $LogDir "fgelev_err.txt")
    if (-not $p.WaitForExit(120000)) {
        Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue
        Write-Warning "fgelev did not finish within 120 s."
        return $result
    }
    foreach ($line in Get-Content $outFile) {
        if ($line -match "^(\w+):\s+(-?[0-9.]+)") {
            $q = $query | Where-Object { $_.Name -eq $Matches[1] }
            if ($q) {
                $result[$q.Name] = [double]::Parse($Matches[2], $inv)
                $cache[$q.Key] = $result[$q.Name]
            }
        }
    }
    $cache | ConvertTo-Json | Set-Content -Path $cacheFile -Encoding utf8
    return $result
}

function Test-TcpPortListening {
    param([int]$Port)
    try {
        return (Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction Stop | Measure-Object).Count -gt 0
    } catch {
        return $false
    }
}

$bridgePython = $VenvPython

# Initial conditions and the FlightGear visual come from the bridge's own
# aircraft profile (AIRCRAFT_PROFILES in jsbsim_bridge.py) rather than a second
# copy of the table here - this script needs the altitude to pre-position
# FlightGear and the package name to download the mesh, and two lists that have
# to agree is one too many.
$profileJson = & $bridgePython (Join-Path $PSScriptRoot "jsbsim_bridge.py") --aircraft $Aircraft --print-profile
if ($LASTEXITCODE -ne 0 -or -not $profileJson) {
    throw "Could not read the aircraft profile for '$Aircraft' from jsbsim_bridge.py."
}
$acProfile = $profileJson | ConvertFrom-Json
if ($null -eq $AltitudeFt) { $AltitudeFt = [double]$acProfile.altitude_ft }
if ($null -eq $AirspeedKts) { $AirspeedKts = [double]$acProfile.airspeed_kts }
if (-not $Start) { $Start = $acProfile.start }
if ($null -eq $BatteryMah) { $BatteryMah = [double]$acProfile.battery_mah }
# Fixed camera at the RC pilot position: offset from the start point along /
# right of the start heading (flat-earth metres -> degrees is plenty for 100 m).
$hdgRad = $HeadingDeg * [math]::PI / 180.0
$northM = $PilotAlongM * [math]::Cos($hdgRad) - $PilotSideM * [math]::Sin($hdgRad)
$eastM = $PilotAlongM * [math]::Sin($hdgRad) + $PilotSideM * [math]::Cos($hdgRad)
$pilotLat = $LatDeg + $northM / 111132.0
$pilotLon = $LonDeg + $eastM / (111320.0 * [math]::Cos($LatDeg * [math]::PI / 180.0))

# Ground elevation: JSBSim's flat ground must sit exactly on the FlightGear
# runway, or the aircraft rests metres above it (KSFO's published 13 ft is
# 4.6 m above the scenery's 28R threshold). Read from the scenery with fgelev
# when FlightGear is launched here; else KSFO's field elevation.
$groundFt = @{ start = 13.0; pilot = 13.0 }
if ($null -ne $TerrainElevationFt) {
    $groundFt = @{ start = [double]$TerrainElevationFt; pilot = [double]$TerrainElevationFt }
} elseif ($FlightGear -and $FgfsPath -and (Test-Path $FgfsPath)) {
    $fgelev = Join-Path (Split-Path $FgfsPath) "fgelev.exe"
    $sceneryPaths = $(if ($FgScenery) { @($FgScenery -split ";") } else { Get-FgSceneryPaths })
    if (-not (Test-Path $fgelev)) {
        Write-Warning "fgelev.exe not found next to fgfs.exe - assuming ground at 13 ft; the aircraft may float above or sink into the runway (set -TerrainElevationFt)."
    } elseif ($sceneryPaths.Count -eq 0) {
        Write-Warning "FlightGear scenery directory not found - assuming ground at 13 ft (set -FgScenery or -TerrainElevationFt)."
    } else {
        $elev = Get-FgGroundElevationM -FgelevPath $fgelev -SceneryPaths $sceneryPaths `
            -Points @{ start = @($LatDeg, $LonDeg); pilot = @($pilotLat, $pilotLon) }
        if ($null -eq $elev.start) {
            Write-Warning "No FlightGear scenery at the start point yet (TerraSync downloads it on this run) - assuming ground at 13 ft. Re-run for the exact ground height."
        } else {
            $groundFt.start = $elev.start / 0.3048
            $groundFt.pilot = $(if ($null -ne $elev.pilot) { $elev.pilot / 0.3048 } else { $groundFt.start })
            Write-Host ("[launch] FlightGear ground elevation: {0:F2} m at the start point" -f $elev.start)
        }
    }
}
$fieldElevationFt = $groundFt.start
$fgAltitudeFt = $(if ($Start -eq "ground") { $fieldElevationFt } else { $AltitudeFt })
$pilotEyeFt = $groundFt.pilot + 1.7 / 0.3048

# FlightGear visual: the repo wrapper (Edge540RC, EDFJetRC) draws an FGAddon
# mesh that has to sit next to it. Which package that is comes from the
# aircraft profile, so a new model only needs an entry there.
$fgWrapperDir = $FgAircraftDir
$fgDownloadDir = $FgDownloadDir
$fgPackage = $acProfile.fg_package
$fgPackageDir = $(if ($fgPackage) { Join-Path $fgDownloadDir $fgPackage } else { "" })
$fgPackageProbe = $(if ($fgPackage) { Join-Path $fgPackageDir $acProfile.fg_probe } else { "" })
$needMesh = $fgPackage -and ($SetupFgAircraft -or ($FlightGear -and -not $FgAircraft))
if ($needMesh) {
    if (Test-Path $fgPackageProbe) {
        Write-Host "[launch] FGAddon $fgPackage already installed in $fgPackageDir"
    } else {
        New-Item -ItemType Directory -Force $fgDownloadDir | Out-Null
        $zip = Join-Path $fgDownloadDir "$fgPackage.zip"
        Write-Host "[launch] Downloading FGAddon $fgPackage (GPL) - this is a one-off and can take a few minutes ..."
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        Invoke-WebRequest -Uri "https://fgaddon.b-cdn.net/Aircraft-2024/$fgPackage.zip" -OutFile $zip -UseBasicParsing
        Expand-Archive -Path $zip -DestinationPath $fgDownloadDir -Force
        Remove-Item $zip
        Write-Host "[launch] Installed $fgPackageDir"
    }
}
if (-not $FgAircraft) {
    if ($acProfile.fg_aircraft -and $fgPackage) {
        if (Test-Path $fgPackageProbe) {
            $FgAircraft = $acProfile.fg_aircraft
        } else {
            $FgAircraft = "c172p"
            if ($FlightGear) {
                Write-Warning "$($acProfile.fg_aircraft) visual not installed - FlightGear shows a c172p instead. Delete $fgDownloadDir and re-run to download it again."
            }
        }
    } else {
        $FgAircraft = $Aircraft
    }
}

# -ReplayLog: the replay is the whole simulation - JSBSim driven by the log -
# so nothing that feeds or configures SITL has anything to talk to.
if ($ReplayLog) {
    if (-not (Test-Path $ReplayLog)) { throw "Blackbox log not found: $ReplayLog" }
    $ReplayLog = (Resolve-Path $ReplayLog).Path
    foreach ($ignored in @("Joystick", "Configurator", "Preset", "FreshEeprom", "Trim", "Gui")) {
        if ($PSBoundParameters.ContainsKey($ignored)) {
            Write-Warning "-$ignored has no effect with -ReplayLog (no SITL runs) - ignored."
        }
    }
    $Joystick = $false; $Configurator = $false; $Preset = ""; $FreshEeprom = $false; $Trim = $false
    $Gui = $false
} elseif (-not (Test-Path $SitlExe)) {
    throw "SITL binary not found at $SitlExe - run .\setup-sitl.ps1 first."
}
if (-not (Test-Path $bridgePython)) {
    throw "Python venv not found at $bridgePython - run .\setup-sitl.ps1 first."
}
if (-not $ReplayLog) {
    foreach ($p in @(9002, 9003)) {
        if (Test-UdpPortInUse -Port $p) {
            Write-Warning "UDP port $p is already in use - another SITL/bridge instance is probably still running. Expect 'no packets' symptoms."
        }
    }
}
if ($FlightGear -and (Test-UdpPortInUse -Port $FgPort)) {
    Write-Warning "UDP port $FgPort is already in use - a leftover FlightGear (or another native-FDM consumer) is probably still running."
}

if ($Gui -and (Test-TcpPortListening -Port $GuiPort)) {
    throw "TCP port $GuiPort is already in use - another bridge with the GUI is probably still running. Stop it, or pass another -GuiPort."
}

if ($FreshEeprom) {
    $eeprom = Join-Path $RunDir "eeprom.bin"
    if (Test-Path $eeprom) {
        Write-Host "[launch] -FreshEeprom: moving $eeprom aside (-> eeprom.bin.bak)"
        Move-Item -Force $eeprom "$eeprom.bak"
    }
}

if (-not $ReplayLog) { Initialize-SitlEeprom }

function Start-Sitl {
    param([string]$LogSuffix = "")
    Start-Process -FilePath $SitlExe -WorkingDirectory $RunDir -WindowStyle Hidden -PassThru `
        -RedirectStandardOutput (Join-Path $LogDir "sitl_stdout$LogSuffix.log") `
        -RedirectStandardError (Join-Path $LogDir "sitl_stderr$LogSuffix.log")
}

# -Preset: push a CLI preset (feature/mixer/aux/gains) into the FC before
# flying. The preset ends in `save`, which reboots the FC - and SITL exits
# instead of restarting itself - so this is start, apply, restart.
if ($Preset) {
    if (-not (Test-Path $Preset)) { throw "Preset file not found: $Preset" }
    Write-Host "[launch] Applying preset $Preset ..."
    $presetSitl = Start-Sitl -LogSuffix "_preset"
    Start-Sleep -Seconds 2
    & $bridgePython (Join-Path $PSScriptRoot "apply_preset.py") --port $ConfiguratorPort $Preset
    if ($LASTEXITCODE -ne 0) {
        if (-not $presetSitl.HasExited) { Stop-Process -Id $presetSitl.Id -Force -ErrorAction SilentlyContinue }
        throw "Preset $Preset was not applied cleanly - see the messages above."
    }
    # `save` reboots; give SITL a moment to exit on its own before forcing it,
    # so it is not killed mid-write with a half-written eeprom.bin.
    if (-not $presetSitl.WaitForExit(5000)) {
        Stop-Process -Id $presetSitl.Id -Force -ErrorAction SilentlyContinue
    }
    Start-Sleep -Seconds 1
}

$sitlProcess = $null
if (-not $ReplayLog) {
    Write-Host "[launch] Starting SITL ($SitlExe, logs in $LogDir) ..."
    $sitlProcess = Start-Sitl
    Start-Sleep -Seconds 1
}

$configuratorProcess = $null
if ($Configurator) {
    # The Configurator needs its own MSP port: 5761 is the joystick's, 5762 the
    # bridge GPS feed's. 5763 exists only if eeprom.bin was created with UART3 MSP
    # (SITL config default since the Configurator port was added).
    $deadline = [DateTime]::UtcNow.AddSeconds(5)
    while (-not (Test-TcpPortListening -Port $ConfiguratorPort) -and -not $sitlProcess.HasExited -and [DateTime]::UtcNow -lt $deadline) {
        Start-Sleep -Milliseconds 250
    }
    if (Test-TcpPortListening -Port $ConfiguratorPort) {
        Write-Host "[launch] Configurator MSP port is up: tcp://127.0.0.1:$ConfiguratorPort (choose Manual in the Configurator's port picker)."
    } elseif (-not $sitlProcess.HasExited) {
        Write-Warning ("SITL is not listening on TCP $ConfiguratorPort - $RunDir\eeprom.bin predates the Configurator port. " +
            "Either delete it (SITL recreates it with the new defaults; this resets saved settings), or run " +
            "'serial 2 1 115200 57600 0 115200' + 'save' in the Configurator CLI over tcp://127.0.0.1:5762 and restart.")
    }

    if (-not (Test-Path (Join-Path $ConfiguratorDir "package.json"))) {
        Write-Warning "Configurator checkout not found at '$ConfiguratorDir' - run .\setup-sitl.ps1, or start it yourself ('pnpm start')."
    } else {
        Write-Host "[launch] Starting Configurator ($ConfiguratorDir, pnpm start) in a new window ..."
        $configuratorProcess = Start-Process -FilePath "cmd.exe" -ArgumentList @("/c", "pnpm start") `
            -WorkingDirectory $ConfiguratorDir -PassThru
    }
}

# FlightGear is launched BEFORE the JSBSim bridge: a first run can take ~90s+
# to bind its native-FDM UDP port (navcache rebuild, TerraSync scenery
# download), and the bridge free-runs the physics from the moment it starts -
# with no RC source the aircraft would burn most of its altitude before
# FlightGear ever renders a frame. Starting the bridge only once FlightGear is
# listening means the whole flight is visible.
$fgProcess = $null
if ($FlightGear -and -not [string]::IsNullOrWhiteSpace($FgfsPath)) {
    if (Test-Path $FgfsPath) {
        Write-Host "[launch] Starting FlightGear ($FgfsPath) ..."
        # --fdm=null: FlightGear runs no physics of its own, it only renders the
        # state JSBSim streams in. --lat/--lon/--altitude only pre-position the
        # camera/scenery load; the incoming native-FDM packets take over
        # immediately, but without them FlightGear loads scenery in the wrong
        # place (or none at all).
        $fgArgs = @(
            "--fg-aircraft=`"$fgWrapperDir;$fgDownloadDir`"",
            "--aircraft=$FgAircraft",
            "--fdm=null",
            "--native-fdm=socket,in,$([int]$FgRate),,$FgPort,udp",
            "--lat=$LatDeg",
            "--lon=$LonDeg",
            "--altitude=$fgAltitudeFt",
            "--heading=$HeadingDeg",
            "--timeofday=noon",
            # FlightGear resets /sim/current-view/view-number to 0 during init,
            # so the Edge540RC wrapper applies this once the sim is up.
            "--prop:/sim/wingflight/start-view=$FgView",
            # Tower view (3) = fixed RC pilot camera: pin the "tower" at the
            # pilot position instead of at the airport's real tower (km away -
            # a 2 m plane would be invisible).
            "--prop:/sim/tower/auto-position=false",
            "--prop:/sim/tower/latitude-deg=$pilotLat",
            "--prop:/sim/tower/longitude-deg=$pilotLon",
            "--prop:/sim/tower/altitude-ft=$pilotEyeFt",
            "--disable-real-weather-fetch",
            "--disable-clouds3d"
        )
        if (-not $NoFgZoom) { $fgArgs += "--config=`"$(Join-Path $PSScriptRoot 'flightgear\autozoom.xml')`"" }
        if ($FgScenery) { $fgArgs += "--fg-scenery=`"$FgScenery`"" }
        $fgArgs += $FgExtraArgs
        $fgProcess = Start-Process -FilePath $FgfsPath -ArgumentList $fgArgs -PassThru

        if ($FgStartupTimeoutSec -gt 0) {
            Write-Host "[launch] Waiting for FlightGear to bind UDP $FgPort (up to ${FgStartupTimeoutSec}s; first run rebuilds navcache/downloads scenery) ..."
            $fgDeadline = [DateTime]::UtcNow.AddSeconds($FgStartupTimeoutSec)
            $fgReady = $false
            while ([DateTime]::UtcNow -lt $fgDeadline) {
                if ($fgProcess.HasExited) {
                    Write-Warning "FlightGear exited during startup (exit code $($fgProcess.ExitCode)) - check %APPDATA%\flightgear.org\fgfs.log. Continuing without it."
                    break
                }
                if (Test-UdpPortInUse -Port $FgPort) { $fgReady = $true; break }
                Start-Sleep -Seconds 2
            }
            if ($fgReady) {
                Write-Host "[launch] FlightGear is listening on UDP $FgPort."
            } elseif (-not $fgProcess.HasExited) {
                Write-Warning "FlightGear did not bind UDP $FgPort within ${FgStartupTimeoutSec}s - starting the bridge anyway (the aircraft will free-fly until FlightGear catches up)."
            }
        }
    } else {
        Write-Warning "FgfsPath '$FgfsPath' not found - skipping automatic FlightGear launch (start it manually with the command the bridge prints below)."
    }
} elseif ($FlightGear) {
    Write-Host "[launch] -FlightGear set but no -FgfsPath given - launch FlightGear manually with the command the bridge prints below (the aircraft free-flies until it connects)."
}

$bridgeArgs = @(
    $bridgeScript,
    "--aircraft", $Aircraft,
    "--rate", $Rate,
    "--altitude-ft", $AltitudeFt,
    "--airspeed-kts", $AirspeedKts,
    "--lat-deg", $LatDeg,
    "--lon-deg", $LonDeg,
    "--heading-deg", $HeadingDeg,
    "--terrain-elevation-ft", $fieldElevationFt,
    "--start", $Start,
    "--wind", $Wind,
    "--battery-mah", $BatteryMah,
    "--aileron-servos", $AileronServos,
    "--imu-noise", $ImuNoise,
    "--baro-noise", $BaroNoise
)
if ($NoBattery) { $bridgeArgs += "--no-battery" }
if ($GimbalLayout) { $bridgeArgs += @("--gimbal-layout", $GimbalLayout) }
if ($NoBaro) { $bridgeArgs += "--no-baro" }
if ($NoFbusEsc) { $bridgeArgs += "--no-fbus-esc" }
if (-not $NoGps) { $bridgeArgs += "--msp-gps" }
if ($Trim) { $bridgeArgs += "--trim" }
if ($Gui) {
    $bridgeArgs += @("--gui", "--gui-port", $GuiPort, "--pilot-along-m", $PilotAlongM, "--pilot-side-m", $PilotSideM)
}
if ($FlightGear) {
    $bridgeArgs += @("--flightgear", "--fg-port", $FgPort, "--fg-rate", $FgRate, "--fg-aircraft", $FgAircraft)
}

if ($ReplayLog) {
    # Same aircraft, position, ground and weather as a SITL flight, so the
    # replay lands on the same runway in FlightGear. --aileron-servos only
    # when asked for: the replay otherwise reads it from the log. (Not
    # $replayArgs: PowerShell names are case-insensitive, and that is the
    # -ReplayArgs parameter.)
    $replayCommand = @(
        (Join-Path $PSScriptRoot "replay_blackbox.py"),
        "`"$ReplayLog`"",
        "--aircraft", $Aircraft,
        "--rate", $Rate,
        "--airspeed-kts", $AirspeedKts,
        "--lat-deg", $LatDeg,
        "--lon-deg", $LonDeg,
        "--heading-deg", $HeadingDeg,
        "--terrain-elevation-ft", $fieldElevationFt,
        "--wind", $Wind,
        "--battery-mah", $BatteryMah
    )
    if ($PSBoundParameters.ContainsKey("AileronServos")) { $replayCommand += @("--aileron-servos", $AileronServos) }
    if ($NoBattery) { $replayCommand += "--no-battery" }
    if ($GimbalLayout) { $replayCommand += @("--gimbal-layout", $GimbalLayout) }
    if ($FlightGear) {
        $replayCommand += @("--flightgear", "--fg-port", $FgPort, "--fg-rate", $FgRate, "--fg-aircraft", $FgAircraft)
    }
    $replayCommand += $ReplayArgs
    Write-Host "[launch] Starting blackbox replay ($ReplayLog) ..."
    $bridgeProcess = Start-Process -FilePath $bridgePython -ArgumentList $replayCommand -WorkingDirectory $RepoRoot -PassThru -NoNewWindow
} else {
    Write-Host "[launch] Starting JSBSim bridge ..."
    $bridgeProcess = Start-Process -FilePath $bridgePython -ArgumentList $bridgeArgs -WorkingDirectory $RepoRoot -PassThru -NoNewWindow
}
# Open the process handle now: without it, ExitCode reads empty once the
# process has gone, and a replay that ended normally looks like a failure.
$null = $bridgeProcess.Handle

if ($Gui) {
    $guiUrl = "http://127.0.0.1:$GuiPort/"
    $guiDeadline = [DateTime]::UtcNow.AddSeconds(20)
    while (-not (Test-TcpPortListening -Port $GuiPort) -and -not $bridgeProcess.HasExited -and [DateTime]::UtcNow -lt $guiDeadline) {
        Start-Sleep -Milliseconds 200
    }
    if (-not (Test-TcpPortListening -Port $GuiPort)) {
        Write-Warning "The GUI did not come up on $guiUrl - see the bridge's output above."
    } elseif ($NoBrowser) {
        Write-Host "[launch] GUI ready: open $guiUrl"
    } else {
        Write-Host "[launch] Opening the GUI: $guiUrl"
        Start-Process $guiUrl
    }
}

$joystickProcess = $null
if ($Joystick) {
    if (-not (Test-Path $joystickScript)) {
        Write-Warning "$joystickScript not found - skipping joystick RC."
    } else {
        Write-Host "[launch] Starting joystick RC bridge ..."
        $joystickArgs = @("`"$joystickScript`"")
        if ($JoystickDevice) { $joystickArgs += @("--joystick", "`"$JoystickDevice`"") }
        # Bidirectional (4D) throttle: 1000 us is full reverse, so an unbound
        # throttle and the frames sent on exit must rest at mid stick instead.
        if ($acProfile.bidir) { $joystickArgs += "--throttle-center" }
        $joystickProcess = Start-Process -FilePath $bridgePython -ArgumentList $joystickArgs `
            -WorkingDirectory $RepoRoot -PassThru
    }
} elseif (-not $ReplayLog) {
    Write-Host "[launch] No RC source started (-Joystick not set). SITL's RX is MSP-only, so without one the mixer stays at failsafe."
}

Write-Host "[launch] Running. Press Ctrl+C to stop."
try {
    while ($true) {
        Start-Sleep -Seconds 1
        if ($sitlProcess -and $sitlProcess.HasExited) {
            Write-Warning "SITL process exited (a Configurator 'Save and reboot' ends it) - see $LogDir\sitl_stderr.log; re-run this script to start again."
            break
        }
        if ($bridgeProcess.HasExited) {
            if ($ReplayLog -and $bridgeProcess.ExitCode -eq 0) {
                Write-Host "[launch] Replay finished."
            } else {
                Write-Warning "$(if ($ReplayLog) { 'Blackbox replay' } else { 'JSBSim bridge' }) exited (exit code $($bridgeProcess.ExitCode)) - see its output above."
            }
            break
        }
        if ($fgProcess -and $fgProcess.HasExited) {
            Write-Warning "FlightGear exited."
            break
        }
    }
} finally {
    if ($StopOnExit) {
        Write-Host "[launch] Stopping child processes ..."
        foreach ($p in @($sitlProcess, $bridgeProcess, $joystickProcess, $fgProcess)) {
            if ($p -and -not $p.HasExited) {
                Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue
            }
        }
        if ($configuratorProcess -and -not $configuratorProcess.HasExited) {
            # pnpm start spawns vite, gulp and NW.js below cmd.exe - take the whole tree.
            taskkill.exe /PID $configuratorProcess.Id /T /F | Out-Null
        }
    }
}
