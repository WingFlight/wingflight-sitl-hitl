<#
.SYNOPSIS
    Fly by hand: the flight simulator in the browser, in one command.

.DESCRIPTION
    Runs sitl\fly.py: the Wingflight firmware as SITL, the JSBSim model and an RC
    flying field in the browser (docs/gui.md). The page does the rest: another
    aircraft, a radio or gamepad on USB, the keyboard, a radio's dongle with
    telemetry (RADIO_LINK.md), wind, the Configurator. Ctrl-C ends it all.

    With -FlightGear, or an option that only sitl\launch.ps1 knows (-ReplayLog,
    -Start, -Joystick, -Fg... and so on), it starts launch.ps1 instead, as

        .\sitl\launch.ps1 -Trim -Joystick -Configurator -StopOnExit

    That one keeps its configuration in work\run, and fly.py one for each
    aircraft in work\fly.

    Everything must already be built - run .\setup-sitl.ps1 once first.

.PARAMETER Aircraft
    What to fly at the start: jet (default), 3d, stol, 4d, or a model's full name.
    The page changes it too.

.PARAMETER Wind
    Gust level at the start: off (default), light, moderate or strong.

.PARAMETER Fresh
    Throw the aircraft's stored settings away and start over.

.PARAMETER NoBrowser
    Don't open the page, just print its address.

.PARAMETER Elf
    Another SITL build than the one in work\wingflight-firmware.

.PARAMETER FlightGear
    Fly in FlightGear, with launch.ps1. Add -Gui to have both viewers.

.PARAMETER FgfsPath
    Path to fgfs.exe, for FlightGear. Default: $env:FGFS_PATH, else the newest
    "C:\Program Files\FlightGear */bin/fgfs.exe", else fgfs.exe on PATH.

.PARAMETER Gui
    With launch.ps1: the browser as a viewer. It only watches there; the sticks
    come from the joystick tool.

.PARAMETER NoConfigurator
    With launch.ps1: don't start the Configurator.

.EXAMPLE
    .\fly.ps1

.EXAMPLE
    .\fly.ps1 -Aircraft stol -Wind light

.EXAMPLE
    # FlightGear, with its chase camera
    .\fly.ps1 -FlightGear -FgView 2

.EXAMPLE
    # Any other launch.ps1 parameter is passed straight through to it
    .\fly.ps1 -JoystickDevice frsky -Start air -AltitudeFt 400 -Gui
#>
[CmdletBinding()]
param(
    [string]$Aircraft = "",
    [ValidateSet("off", "light", "moderate", "strong")]
    [string]$Wind = "off",
    [switch]$Fresh,
    [switch]$NoBrowser,
    [string]$Elf = "",
    [string]$FgfsPath = "",
    [switch]$Gui,
    [switch]$FlightGear,
    [switch]$NoConfigurator,
    # anything else goes to sitl\launch.ps1 unchanged
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$LaunchArgs = @()
)

$ErrorActionPreference = "Stop"

. (Join-Path $PSScriptRoot "sitl\common.ps1")

function Resolve-FgfsPath {
    param([string]$Explicit)
    foreach ($candidate in @($Explicit, $env:FGFS_PATH)) {
        if ($candidate) {
            if (Test-Path $candidate) { return (Resolve-Path $candidate).Path }
            throw "fgfs.exe not found at '$candidate'."
        }
    }
    # Newest install first, so "FlightGear 2024.1" wins over "FlightGear 2020.3".
    foreach ($root in @($env:ProgramFiles, ${env:ProgramFiles(x86)})) {
        if (-not $root) { continue }
        $found = Get-ChildItem -Path $root -Filter "FlightGear*" -Directory -ErrorAction SilentlyContinue |
            Sort-Object Name -Descending |
            ForEach-Object { Join-Path $_.FullName "bin\fgfs.exe" } |
            Where-Object { Test-Path $_ } |
            Select-Object -First 1
        if ($found) { return $found }
    }
    $onPath = Get-Command fgfs.exe -ErrorAction SilentlyContinue
    if ($onPath) { return $onPath.Source }
    return ""
}

if (-not $Elf) { $Elf = $SitlExe }
if (-not (Test-Path $Elf)) {
    throw "SITL is not built yet ($Elf missing) - run .\setup-sitl.ps1 first."
}

if (-not ($FlightGear -or $FgfsPath -or $Gui -or $LaunchArgs)) {
    $flyArgs = @($FlyScript, $Elf, "--wind", $Wind)
    if ($Aircraft) { $flyArgs += @("--aircraft", $Aircraft) }
    if ($Fresh) { $flyArgs += "--fresh" }
    if ($NoBrowser) { $flyArgs += "--no-browser" }
    & $VenvPython @flyArgs
    exit $LASTEXITCODE
}
foreach ($name in @("Fresh", "NoBrowser", "Elf")) {
    if ($PSBoundParameters.ContainsKey($name)) {
        throw "-$name is for the simulator in the browser, and the other options start launch.ps1."
    }
}

function ConvertTo-ParameterTable {
    # Turn leftover "-Name value" / "-Switch" tokens into a splattable hashtable.
    # Splatting an ARRAY would not work: PowerShell passes its elements as
    # positional values, so "-Trim" ends up bound to launch.ps1's -Aircraft.
    param([string[]]$Tokens)
    $table = @{}
    for ($i = 0; $i -lt $Tokens.Count; $i++) {
        $token = $Tokens[$i]
        if ($token -notmatch '^-[A-Za-z]') {
            throw "Don't understand '$token' - pass launch.ps1 options by name, e.g. -FgView 2."
        }
        $name = $token.TrimStart('-')
        # A value may itself start with '-' when it's negative (-LonDeg -122.36),
        # so only a leading '-' followed by a letter starts the next parameter.
        if ($i + 1 -lt $Tokens.Count -and $Tokens[$i + 1] -notmatch '^-[A-Za-z]') {
            $table[$name] = $Tokens[$i + 1]
            $i++
        } else {
            $table[$name] = $true
        }
    }
    return $table
}

# Options that only mean something in FlightGear select it, and a replay needs it
# because the browser can't show one yet.
$isReplay = [bool]($LaunchArgs -match '^-ReplayLog$')
$useFlightGear = $FlightGear -or $FgfsPath -or $isReplay -or [bool]($LaunchArgs -match '^-Fg[A-Za-z]+$')
$useGui = -not $isReplay -and ($Gui -or -not $useFlightGear)
$fgfs = $(if ($useFlightGear) { Resolve-FgfsPath -Explicit $FgfsPath } else { "" })
$launch = @{ Trim = $true; Joystick = $true; Wind = $Wind; StopOnExit = $true }
if ($Aircraft) {
    $names = @{ jet = "wingflight_edf_jet"; "3d" = "wingflight_3d_2m"; stol = "wingflight_stol_1m6"; "4d" = "wingflight_4d_shock" }
    $launch["Aircraft"] = $(if ($names.ContainsKey($Aircraft)) { $names[$Aircraft] } else { $Aircraft })
}
if (-not $NoConfigurator) { $launch["Configurator"] = $true }
if ($useGui) { $launch["Gui"] = $true }
if ($fgfs) {
    Write-Host "[fly] FlightGear: $fgfs"
    $launch["FlightGear"] = $true
    $launch["FgfsPath"] = $fgfs
} elseif ($useFlightGear) {
    Write-Warning "fgfs.exe not found - continuing without FlightGear. Leave out the FlightGear options to fly in the browser, pass -FgfsPath '<path to fgfs.exe>' or set FGFS_PATH."
}

# A missing joystick is the one failure that is invisible: launch.ps1 starts the
# RC bridge in its own window, so "no joystick detected" flashes past and SITL
# then sits at failsafe with nothing to fly it.
# Only stdout is discarded here - merging stderr (2>&1) would turn the tool's
# "no joystick" message into a terminating error under $ErrorActionPreference.
if (Test-Path $VenvPython) {
    & $VenvPython $JoystickScript --list-joysticks | Out-Null
    if ($LASTEXITCODE -ne 0) {
        Write-Warning "No joystick/gamepad detected - plug one in before flying, or SITL stays at failsafe (nothing will respond)."
    }
}

foreach ($entry in (ConvertTo-ParameterTable -Tokens $LaunchArgs).GetEnumerator()) {
    $launch[$entry.Key] = $entry.Value   # an explicit option wins over the defaults above
}

Write-Host ("[fly] .\sitl\launch.ps1 " + (($launch.GetEnumerator() | Sort-Object Key | ForEach-Object {
    if ($_.Value -is [bool]) { "-$($_.Key)" } else { "-$($_.Key) $($_.Value)" } }) -join " "))
& (Join-Path $PSScriptRoot "sitl\launch.ps1") @launch
