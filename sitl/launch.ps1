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
    aerobatic model in models/jsbsim/aircraft). The models bundled with the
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

.PARAMETER PilotAlongM / PilotSideM
    Fixed-camera (Tower view) position relative to the start point: metres
    along the start heading and to its right (negative = left). Default 0 / 15:
    right beside the take-off point, 15 m from the aircraft. Eye height is
    1.7 m above the scenery there.

.PARAMETER Wind
    Wind and gusts: off (default), light, moderate or strong - a mean wind of
    3 / 6 / 9 m/s at 6 m height, blowing straight down the start heading (a
    headwind for the take-off), weaker near the ground, with Dryden gusts that
    scale with it.

.PARAMETER BatteryMah / NoBattery
    12S flight pack capacity (default 5000 mAh). The pack voltage follows its
    charge, so full throttle weakens over a flight; a crash reset gives a
    fresh pack. -NoBattery keeps a full 50.4 V pack all the time.

.PARAMETER ImuNoise
    Gyro/accelerometer noise and RPM-dependent vibration fed to SITL, as a
    multiple of the built-in level (default 1; 0 = perfect sensors).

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

.PARAMETER StopOnExit
    Stop the SITL/bridge/FlightGear/joystick/Configurator child processes when this script exits.

.EXAMPLE
    .\sitl\launch.ps1 -Trim -StopOnExit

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
    [double]$BatteryMah = 5000.0,
    [switch]$NoBattery,
    [double]$ImuNoise = 1.0,
    [switch]$Trim,
    [switch]$FlightGear,
    [string]$FgfsPath = "",
    [string]$FgAircraft = "",
    [switch]$SetupFgAircraft,
    [int]$FgPort = 5550,
    [double]$FgRate = 30.0,
    [string[]]$FgExtraArgs = @(),
    [int]$FgStartupTimeoutSec = 300,
    [string]$FgScenery = "",
    [Nullable[double]]$TerrainElevationFt = $null,
    [switch]$Joystick,
    [string]$JoystickDevice = "",
    [switch]$Configurator,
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

# Initial conditions: per-aircraft defaults, kept in sync with AIRCRAFT_IC_DEFAULTS
# in jsbsim_bridge.py (FlightGear's pre-positioning needs the altitude too).
if ($null -eq $AltitudeFt) { $AltitudeFt = $(if ($Aircraft -eq "wingflight_3d_2m") { 200.0 } else { 3000.0 }) }
if ($null -eq $AirspeedKts) { $AirspeedKts = $(if ($Aircraft -eq "wingflight_3d_2m") { 40.0 } else { 90.0 }) }
if (-not $Start) { $Start = $(if ($Aircraft -eq "wingflight_3d_2m") { "ground" } else { "air" }) }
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

# FlightGear visual: Edge540RC (repo wrapper) needs FGAddon's ZivkoEdge next to it.
$fgWrapperDir = $FgAircraftDir
$fgDownloadDir = $FgDownloadDir
$fgEdgeDir = Join-Path $fgDownloadDir "ZivkoEdge"
$needEdge = $SetupFgAircraft -or ($FlightGear -and -not $FgAircraft -and $Aircraft -eq "wingflight_3d_2m")
if ($needEdge) {
    if (Test-Path (Join-Path $fgEdgeDir "ZivkoEdge540-set.xml")) {
        Write-Host "[launch] FGAddon ZivkoEdge already installed in $fgEdgeDir"
    } else {
        New-Item -ItemType Directory -Force $fgDownloadDir | Out-Null
        $zip = Join-Path $fgDownloadDir "ZivkoEdge.zip"
        Write-Host "[launch] Downloading FGAddon ZivkoEdge (Edge 540, GPL) ..."
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        Invoke-WebRequest -Uri "https://fgaddon.b-cdn.net/Aircraft-2024/ZivkoEdge.zip" -OutFile $zip -UseBasicParsing
        Expand-Archive -Path $zip -DestinationPath $fgDownloadDir -Force
        Remove-Item $zip
        Write-Host "[launch] Installed $fgEdgeDir"
    }
}
if (-not $FgAircraft) {
    if ($Aircraft -eq "wingflight_3d_2m") {
        if (Test-Path (Join-Path $fgEdgeDir "ZivkoEdge540-set.xml")) {
            $FgAircraft = "Edge540RC"
        } else {
            $FgAircraft = "c172p"
            if ($FlightGear) {
                Write-Warning "Edge 540 visual not installed - FlightGear shows a c172p instead. Delete $fgDownloadDir and re-run to download it again."
            }
        }
    } else {
        $FgAircraft = $Aircraft
    }
}

if (-not (Test-Path $SitlExe)) {
    throw "SITL binary not found at $SitlExe - run .\setup-sitl.ps1 first."
}
if (-not (Test-Path $bridgePython)) {
    throw "Python venv not found at $bridgePython - run .\setup-sitl.ps1 first."
}
foreach ($p in @(9002, 9003)) {
    if (Test-UdpPortInUse -Port $p) {
        Write-Warning "UDP port $p is already in use - another SITL/bridge instance is probably still running. Expect 'no packets' symptoms."
    }
}
if ($FlightGear -and (Test-UdpPortInUse -Port $FgPort)) {
    Write-Warning "UDP port $FgPort is already in use - a leftover FlightGear (or another native-FDM consumer) is probably still running."
}

Initialize-SitlEeprom

Write-Host "[launch] Starting SITL ($SitlExe, logs in $LogDir) ..."
$sitlProcess = Start-Process -FilePath $SitlExe -WorkingDirectory $RunDir -WindowStyle Hidden -PassThru `
    -RedirectStandardOutput (Join-Path $LogDir "sitl_stdout.log") `
    -RedirectStandardError (Join-Path $LogDir "sitl_stderr.log")
Start-Sleep -Seconds 1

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
    "--imu-noise", $ImuNoise
)
if ($NoBattery) { $bridgeArgs += "--no-battery" }
if ($Trim) { $bridgeArgs += "--trim" }
if ($FlightGear) {
    $bridgeArgs += @("--flightgear", "--fg-port", $FgPort, "--fg-rate", $FgRate, "--fg-aircraft", $FgAircraft)
}

Write-Host "[launch] Starting JSBSim bridge ..."
$bridgeProcess = Start-Process -FilePath $bridgePython -ArgumentList $bridgeArgs -WorkingDirectory $RepoRoot -PassThru -NoNewWindow

$joystickProcess = $null
if ($Joystick) {
    if (-not (Test-Path $joystickScript)) {
        Write-Warning "$joystickScript not found - skipping joystick RC."
    } else {
        Write-Host "[launch] Starting joystick RC bridge ..."
        $joystickArgs = @("`"$joystickScript`"")
        if ($JoystickDevice) { $joystickArgs += @("--joystick", "`"$JoystickDevice`"") }
        $joystickProcess = Start-Process -FilePath $bridgePython -ArgumentList $joystickArgs `
            -WorkingDirectory $RepoRoot -PassThru
    }
} else {
    Write-Host "[launch] No RC source started (-Joystick not set). SITL's RX is MSP-only, so without one the mixer stays at failsafe."
}

Write-Host "[launch] Running. Press Ctrl+C to stop."
try {
    while ($true) {
        Start-Sleep -Seconds 1
        if ($sitlProcess.HasExited) {
            Write-Warning "SITL process exited (a Configurator 'Save and reboot' ends it) - see $LogDir\sitl_stderr.log; re-run this script to start again."
            break
        }
        if ($bridgeProcess.HasExited) {
            Write-Warning "JSBSim bridge exited (exit code $($bridgeProcess.ExitCode)) - see its output above."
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
