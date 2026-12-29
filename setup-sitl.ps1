<#
.SYNOPSIS
    Set up and launch Wingflight SITL in one go.

.DESCRIPTION
    1. Clones (or fast-forwards) the firmware and configurator into work/.
    2. Installs the native SITL toolchain (make mingw_sdk_install, firmware repo).
    3. Creates work/venv with the pinned Python requirements.
    4. Installs the configurator's dependencies (make init).
    5. Builds SITL (make TARGET=SITL).
    6. Launches SITL + JSBSim bridge + Configurator via sitl/launch.ps1. To fly in
       the browser instead: -NoLaunch here, then .\fly.ps1.

    Every step is skipped when already up to date, so re-running is the normal
    way to pull, rebuild and fly. To use existing checkouts instead of work/,
    set WINGFLIGHT_FIRMWARE_DIR / WINGFLIGHT_CONFIGURATOR_DIR; those are used
    as-is (never switched or pulled).

.EXAMPLE
    .\setup-sitl.ps1

.EXAMPLE
    .\setup-sitl.ps1 -Joystick -FlightGear -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"

.EXAMPLE
    # Rebuild local firmware edits without pulling, don't launch
    .\setup-sitl.ps1 -NoUpdate -NoLaunch
#>
param(
    [string]$FirmwareRepo = "https://github.com/WingFlight/wingflight-firmware.git",
    [string]$FirmwareBranch = "master",
    [string]$ConfiguratorRepo = "https://github.com/WingFlight/wingflight-configurator.git",
    [string]$ConfiguratorBranch = "master",
    # Don't fetch/pull existing checkouts.
    [switch]$NoUpdate,
    # Skip the configurator entirely (checkout, install and launch).
    [switch]$NoConfigurator,
    # make clean before building.
    [switch]$Clean,
    # Prepare and build only.
    [switch]$NoLaunch,
    # Forwarded to sitl/launch.ps1:
    [string]$Aircraft = "wingflight_3d_2m",
    [switch]$Joystick,
    # The flight simulator GUI in the browser (docs/gui.md).
    [switch]$Gui,
    [switch]$FlightGear,
    [string]$FgfsPath = "",
    # Wind and gusts: off, light, moderate or strong.
    [ValidateSet("off", "light", "moderate", "strong")]
    [string]$Wind = "off"
)

$ErrorActionPreference = "Stop"

. (Join-Path $PSScriptRoot "sitl\common.ps1")

function Write-Step([string]$Text) {
    Write-Host ""
    Write-Host "==> $Text" -ForegroundColor Cyan
}

function Invoke-Native {
    # Runs a native command in $Dir, streams its output, and fails on a non-zero exit code.
    param([string]$Dir, [string]$Exe, [string[]]$Arguments)
    # Progress output on stderr (git, make) must not become a terminating error.
    $ErrorActionPreference = "Continue"
    Push-Location $Dir
    try {
        & $Exe @Arguments | ForEach-Object { Write-Host $_ }
        if ($LASTEXITCODE -ne 0) { throw "'$Exe $($Arguments -join ' ')' failed (exit $LASTEXITCODE) in $Dir" }
    } finally {
        Pop-Location
    }
}

function Get-FileHashOrEmpty([string]$Path) {
    if (Test-Path $Path) { return (Get-FileHash -Algorithm SHA256 $Path).Hash }
    return ""
}

function Sync-Checkout {
    param([string]$Name, [string]$Dir, [string]$Url, [string]$Branch)

    if (-not (Test-Path (Join-Path $Dir ".git"))) {
        Write-Step "Cloning $Name ($Branch)"
        Invoke-Native $WorkDir "git" @("clone", "--branch", $Branch, $Url, $Dir)
        return
    }
    if (-not $Dir.StartsWith($WorkDir, [StringComparison]::OrdinalIgnoreCase)) {
        Write-Step "Using external $Name checkout as-is: $Dir"
        return
    }
    if ($NoUpdate) {
        Write-Step "Skipping update of $Name (-NoUpdate)"
        return
    }
    if (git -C $Dir status --porcelain --untracked-files=no) {
        Write-Warning "$Name has local changes - not updating $Dir"
        return
    }
    Write-Step "Updating $Name ($Branch)"
    Invoke-Native $Dir "git" @("fetch", "origin", $Branch)
    Invoke-Native $Dir "git" @("checkout", $Branch)
    Invoke-Native $Dir "git" @("merge", "--ff-only", "origin/$Branch")
}

# --- Prerequisites ----------------------------------------------------------

Write-Step "Checking prerequisites"
$required = @("git", "make", "python")
$toolchainDir = Join-Path $FirmwareDir "tools\mingw64"
if (-not (Test-Path "$toolchainDir\bin\gcc.exe")) { $required += @("curl.exe", "unzip") }
if (-not $NoConfigurator) { $required += @("node", "pnpm") }
$missing = $required | Where-Object { -not (Get-Command $_ -ErrorAction SilentlyContinue) }
if ($missing) {
    throw ("Missing on PATH: $($missing -join ', '). See README.md > Requirements " +
        "(make/unzip: MSYS2 'pacman -S make unzip', add C:\msys64\usr\bin to PATH).")
}
$pyVersion = & python -c "import sys; print('%d.%d' % sys.version_info[:2])"
if ([version]$pyVersion -lt [version]"3.10") { throw "Python 3.10+ required, found $pyVersion" }
Write-Host "OK"

# --- Flight models ----------------------------------------------------------

# models/ is the public wingflight-sim-models repo, as a submodule: fetched on the first
# run, and moved to the commit this repo pins whenever that changes
Write-Step "Updating flight models (models/)"
Invoke-Native $RepoRoot "git" @("submodule", "update", "--init", "models")

# --- Checkouts --------------------------------------------------------------

Sync-Checkout "firmware" $FirmwareDir $FirmwareRepo $FirmwareBranch
if (-not $NoConfigurator) {
    Sync-Checkout "configurator" $ConfiguratorDir $ConfiguratorRepo $ConfiguratorBranch
}

# --- Toolchain --------------------------------------------------------------

if (-not (Test-Path "$toolchainDir\bin\gcc.exe")) {
    Write-Step "Installing MinGW-w64 toolchain (~130 MB, once)"
    try {
        Invoke-Native $FirmwareDir "make" @("mingw_sdk_install")
    } catch {
        # A partial zip would otherwise be reused (curl -z) and fail to unzip on the next run.
        Remove-Item (Join-Path $FirmwareDir "downloads\winlibs-*.zip") -Force -ErrorAction SilentlyContinue
        throw
    }
}

# --- Python venv ------------------------------------------------------------

$reqMarker = Join-Path $VenvDir ".requirements.sha256"
if (-not (Test-Path $VenvPython)) {
    Write-Step "Creating Python venv ($VenvDir)"
    Invoke-Native $RepoRoot "python" @("-m", "venv", $VenvDir)
}
$reqHash = Get-FileHashOrEmpty $Requirements
if ((Get-Content $reqMarker -ErrorAction SilentlyContinue) -ne $reqHash) {
    Write-Step "Installing Python requirements"
    Invoke-Native $RepoRoot $VenvPython @("-m", "pip", "install", "--disable-pip-version-check", "-r", $Requirements)
    Set-Content -Path $reqMarker -Value $reqHash
}

# --- Configurator dependencies ---------------------------------------------

if (-not $NoConfigurator) {
    $lockMarker = Join-Path $ConfiguratorDir "node_modules\.wingflight-sitl-lock.sha256"
    $lockHash = Get-FileHashOrEmpty (Join-Path $ConfiguratorDir "pnpm-lock.yaml")
    if ((Get-Content $lockMarker -ErrorAction SilentlyContinue) -ne $lockHash) {
        Write-Step "Installing configurator dependencies (make init)"
        Invoke-Native $ConfiguratorDir "make" @("init")
        Set-Content -Path $lockMarker -Value $lockHash
    }
}

# --- Build ------------------------------------------------------------------

if ($Clean) {
    Write-Step "Cleaning SITL build"
    Invoke-Native $FirmwareDir "make" @("TARGET=SITL", "clean")
}
Write-Step "Building SITL"
Invoke-Native $FirmwareDir "make" @("TARGET=SITL", "DEBUG=GDB", "-j", [Environment]::ProcessorCount)
Write-Host "Built $SitlExe"

# --- Launch -----------------------------------------------------------------

if ($NoLaunch) {
    Write-Step "Done. Fly with: .\fly.ps1"
    return
}

Write-Step "Launching SITL"
$launchArgs = @{
    Aircraft     = $Aircraft
    Trim         = $true
    StopOnExit   = $true
    Configurator = -not $NoConfigurator
    Joystick     = [bool]$Joystick
    Gui          = [bool]$Gui
    FlightGear   = [bool]$FlightGear
    FgfsPath     = $FgfsPath
    Wind         = $Wind
}
& (Join-Path $RepoRoot "sitl\launch.ps1") @launchArgs
