<#
.SYNOPSIS
    Quick launch: the full flying setup in one command.

.DESCRIPTION
    Shorthand for the usual "everything on" launch:

        .\sitl\launch.ps1 -Trim -Joystick -Configurator -Gui `
            -Wind moderate -StopOnExit

    SITL, the JSBSim bridge, the browser flight simulator (docs/gui.md), the
    Configurator and the USB joystick RC bridge, trimmed for level flight, in
    moderate wind, with every child process stopped again when this script exits.

    With -FlightGear it uses FlightGear instead of the browser. FlightGear is
    also used when an option needs it: -FgfsPath, any -Fg... option of
    launch.ps1, or -ReplayLog, which the browser can't show yet.

    Everything must already be built - run .\setup-sitl.ps1 once first.

.PARAMETER FgfsPath
    Path to fgfs.exe, for FlightGear. Default: $env:FGFS_PATH, else the newest
    "C:\Program Files\FlightGear */bin/fgfs.exe", else fgfs.exe on PATH.

.PARAMETER Wind
    Gust level: off, light, moderate (default here) or strong.

.PARAMETER FlightGear
    Fly in FlightGear instead of the browser. Add -Gui to have both.

.PARAMETER Gui
    Fly in the browser. This is the default; only needed to have both viewers.

.PARAMETER NoConfigurator
    Don't start the Configurator (saves a few seconds and a pnpm window).

.EXAMPLE
    .\fly.ps1

.EXAMPLE
    # FlightGear instead of the browser
    .\fly.ps1 -FlightGear

.EXAMPLE
    # Calm air, FlightGear with its chase camera
    .\fly.ps1 -Wind off -FgView 2

.EXAMPLE
    # Any other launch.ps1 parameter is passed straight through
    .\fly.ps1 -JoystickDevice frsky -Start air -AltitudeFt 400
#>
[CmdletBinding()]
param(
    [string]$FgfsPath = "",
    [ValidateSet("off", "light", "moderate", "strong")]
    [string]$Wind = "moderate",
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

if (-not (Test-Path $SitlExe)) {
    throw "SITL is not built yet ($SitlExe missing) - run .\setup-sitl.ps1 first."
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

# The browser is the default viewer. Options that only mean something in FlightGear
# select it, and a replay needs it because the browser can't show one yet.
$isReplay = [bool]($LaunchArgs -match '^-ReplayLog$')
$useFlightGear = $FlightGear -or $FgfsPath -or $isReplay -or [bool]($LaunchArgs -match '^-Fg[A-Za-z]+$')
$useGui = -not $isReplay -and ($Gui -or -not $useFlightGear)
$fgfs = $(if ($useFlightGear) { Resolve-FgfsPath -Explicit $FgfsPath } else { "" })
$launch = @{ Trim = $true; Joystick = $true; Wind = $Wind; StopOnExit = $true }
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
