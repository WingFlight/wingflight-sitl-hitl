#!/usr/bin/env bash
#
# Sets up the Wingflight flight simulator and starts it in the browser (Linux, WSL):
#
#   curl -fsSL https://raw.githubusercontent.com/WingFlight/wingflight-sitl-hitl/main/quickstart.sh | bash
#
# Run it again to update and fly. On Windows use quickstart.ps1, which runs this script.
#
# It gets this repository (into ~/wingflight-sim, unless the script is started from a
# checkout), the firmware, Python and JSBSim, and compiles the firmware for the PC (SITL).
# All of it stays in that folder, the firmware and the tools under work/: delete it to
# uninstall. setup-sitl.ps1 is independent of it: that one is for developing, with a local
# Configurator, FlightGear and the joystick tool.

set -euo pipefail

SIM_URL=https://github.com/WingFlight/wingflight-sitl-hitl.git
FIRMWARE_URL=https://github.com/WingFlight/wingflight-firmware.git

PYTHON_RELEASE=20261215       # https://github.com/astral-sh/python-build-standalone
PYTHON_VERSION=3.12.16
PYTHON_SHA_linux=482ab7e324d42b0701f9ae88a8a86e9591b84a9a89d69e91d760796474609aad
PYTHON_SHA_windows=51ce1061f62891598a63d3adefd55d4e6381ac82f2d2dbc7fe352511789831da

usage() {
    cat <<'END'
usage: quickstart.sh [options] [options of sitl/fly.py, e.g. --aircraft stol]

  --dir DIR        where to install (default: this checkout, or ~/wingflight-sim)
  --firmware REF   firmware branch, tag or pull/<number>/head (default: master)
  --no-update      use what is there, without looking for updates
  --no-start       set up only
END
}

say()  { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33mWarning: %s\033[0m\n' "$*" >&2; }
die()  { printf '\n\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

# Commands the setup needs; offers to install the missing ones with the system's package manager
need_tools() {
    local missing=() tool install answer
    for tool in git make gcc curl; do
        command -v "$tool" >/dev/null || missing+=("$tool")
    done
    [ ${#missing[@]} -gt 0 ] || return 0

    if   command -v apt-get >/dev/null; then install='apt-get install -y git make gcc libc6-dev curl ca-certificates'
    elif command -v dnf     >/dev/null; then install='dnf install -y git make gcc glibc-devel curl'
    elif command -v pacman  >/dev/null; then install='pacman -S --needed --noconfirm git make gcc curl'
    elif command -v zypper  >/dev/null; then install='zypper --non-interactive install git make gcc glibc-devel curl'
    else die "please install: ${missing[*]}"
    fi
    [ "$(id -u)" = 0 ] || install="sudo $install"

    echo "Missing: ${missing[*]}"
    # stdin is the script itself in "curl | bash": ask on the terminal
    ( : </dev/tty ) 2>/dev/null || die "please run: $install"
    read -r -p "Install with '$install'? [Y/n] " answer </dev/tty || die "please run: $install"
    case "$answer" in [nN]*) die "please run: $install" ;; esac
    if [[ "$install" == *apt-get* ]]; then ${install%%apt-get*} apt-get update; fi
    $install </dev/tty
}

get_simulator() {
    local models="$SIM/models/jsbsim" update=0
    if [ ! -f "$SIM/sitl/fly.py" ]; then
        say "Getting the simulator into $SIM"
        # not "git clone": on Windows work/ is there already
        mkdir -p "$SIM"
        [ -z "$(ls -A "$SIM" | grep -v -x -e work -e .git || true)" ] \
            || die "$SIM exists and is something else. Choose another folder with --dir"
        git init -q "$SIM"
        git -C "$SIM" config remote.origin.url "$SIM_URL"
        git -C "$SIM" config remote.origin.fetch '+refs/heads/*:refs/remotes/origin/*'
        git -C "$SIM" fetch origin main
        git -C "$SIM" checkout -q -B main --track origin/main
        update=1
    elif [ "$UPDATE" = 1 ] && [ "$(git -C "$SIM" symbolic-ref -q --short HEAD 2>/dev/null)" = main ]; then
        # any other branch is somebody's work: left alone
        say "Updating the simulator"
        update=1
        git -C "$SIM" pull --ff-only || warn "not updated, using the simulator as it is"
    fi
    # the flight models, in the version that belongs to this one
    if [ "$update" = 1 ] || [ ! -d "$models" ]; then
        git -C "$SIM" submodule update --init models \
            || { [ -d "$models" ] || die "could not get the flight models"; warn "flight models not updated"; }
    fi
}

get_firmware() {
    # no update, and no other firmware asked for: keep the one that is there
    if [ "$UPDATE" = 0 ] && [ -f "$WORK/firmware.ref" ] \
       && [ "${FIRMWARE:-$(cat "$WORK/firmware.ref")}" = "$(cat "$WORK/firmware.ref")" ]; then return; fi
    FIRMWARE=${FIRMWARE:-master}
    say "Getting the firmware ($FIRMWARE)"
    [ -d "$FW/.git" ] || git init -q "$FW"
    # checkout refuses to overwrite changes made in there
    if ! { git -C "$FW" fetch --depth 1 "$FIRMWARE_URL" "$FIRMWARE" \
           && git -C "$FW" checkout -q --detach FETCH_HEAD; }; then
        # never fly another firmware than the one asked for
        [ -f "$ELF" ] && [ "$FIRMWARE" = "$(cat "$WORK/firmware.ref" 2>/dev/null)" ] \
            || die "could not get the firmware $FIRMWARE"
        warn "not updated, using the firmware as it is"
    fi
    echo "$FIRMWARE" > "$WORK/firmware.ref"
    git -C "$FW" log -1 --format='%h %s (%cs)'
}

build_firmware() {
    # The makefile wants the ARM compiler's folder to exist for every target, but the SITL is
    # built with the PC's own: any folder does, and saves the download.
    # -w: warnings of newer compilers than the firmware's own would stop the build.
    # JFLAG: the makefile calls itself with that many jobs, whatever -j says.
    local url options=(-C "$FW" --no-print-directory TARGET=SITL ARM_SDK_DIR=. EXTRA_FLAGS=-w "JFLAG=-j $(nproc)")

    if [ "$WINDOWS" = 1 ] && [ ! -f "$FW/tools/mingw64/.complete" ]; then
        say "Getting the compiler (220 MB)"
        rm -rf "$FW/tools/mingw64"
        # downloaded here, make only unpacks it: the makefile's own download does not check the
        # server's certificate, and would keep half a file for the next try
        url=$(tr -d '\r' < "$FW/make/tools.mk" | sed -n 's/^MINGW_SDK_URL *:= *//p')
        mkdir -p "$FW/downloads"
        rm -f "$FW"/downloads/winlibs-*.zip
        curl -fL --retry 3 --progress-bar -o "$FW/downloads/compiler.tmp" "$url" || die "could not download the compiler"
        mv "$FW/downloads/compiler.tmp" "$FW/downloads/${url##*/}"
        make "${options[@]}" mingw_sdk_install
        touch "$FW/tools/mingw64/.complete"
        rm -f "$FW"/downloads/winlibs-*.zip
    fi

    say "Compiling the firmware"
    make "${options[@]}" \
        || die "the firmware did not compile. If a simulator is still running, end it and try again"
    [ -f "$ELF" ] || die "the build left no $ELF"
}

# JSBSim, the flight model, comes as a compiled package for certain Python versions only. So this
# gets a Python of its own, that needs no installation, and leaves the one of the system alone
get_python() {
    local platform sha jsbsim complete tmp="$WORK/python.tmp"
    if [ "$WINDOWS" = 1 ]; then
        platform=x86_64-pc-windows-msvc sha=$PYTHON_SHA_windows PYTHON=$WORK/python/python.exe
    else
        [ "$(uname -m)" = x86_64 ] || die "JSBSim has no package for $(uname -m), only for x86_64"
        platform=x86_64-unknown-linux-gnu sha=$PYTHON_SHA_linux PYTHON=$WORK/python/bin/python3
    fi
    jsbsim=$(tr -d '\r' < "$SIM/sitl/requirements.txt" | grep '^jsbsim==')
    complete="Python $PYTHON_VERSION+$PYTHON_RELEASE $jsbsim"
    [ "$complete" != "$(cat "$WORK/python/.complete" 2>/dev/null)" ] || return 0

    say "Getting Python and JSBSim (60 MB)"
    rm -rf "$tmp" "$WORK/python"
    mkdir -p "$tmp"
    curl -fL --retry 3 --progress-bar -o "$tmp/python.tar.gz" \
        "https://github.com/astral-sh/python-build-standalone/releases/download/$PYTHON_RELEASE/cpython-$PYTHON_VERSION%2B$PYTHON_RELEASE-$platform-install_only_stripped.tar.gz" \
        || die "could not download Python"
    echo "$sha  $tmp/python.tar.gz" | sha256sum -c --quiet - || die "the download of Python is damaged, please try again"
    tar -xzf "$tmp/python.tar.gz" -C "$WORK"
    rm -rf "$tmp"
    # -s, --isolated: without the packages and settings of the user's other Pythons
    "$PYTHON" -s -m pip --isolated install -q --no-warn-script-location --no-cache-dir --disable-pip-version-check --only-binary :all: "$jsbsim"
    if ! "$PYTHON" -s -c 'import jsbsim'; then
        [ "$WINDOWS" = 0 ] || die "JSBSim does not start. Install https://aka.ms/vs/17/release/vc_redist.x64.exe and try again"
        die "JSBSim does not run on this system"
    fi
    echo "$complete" > "$WORK/python/.complete"
}

main() {
    local here="" start=1
    SIM="" FIRMWARE="" UPDATE=1 WINDOWS=0 PYTHON="" FLY_ARGS=()

    while [ $# -gt 0 ]; do
        case "$1" in
            --dir)       SIM=${2:?--dir needs a folder}; shift 2 ;;
            --firmware)  FIRMWARE=${2:?--firmware needs a branch or tag}; shift 2 ;;
            --no-update) UPDATE=0; shift ;;
            --no-start)  start=0; shift ;;
            -h|--help)   usage; return ;;
            *)           FLY_ARGS+=("$1"); shift ;;
        esac
    done

    case "$(uname -s)" in
        Linux) ;;
        MSYS*|MINGW*) WINDOWS=1 ;;
        *) die "the simulated flight controller can be built on Linux and Windows only, not on $(uname -s)" ;;
    esac

    # BASH_SOURCE is empty in "curl | bash"
    if [ -z "$SIM" ]; then
        [ -z "${BASH_SOURCE[0]:-}" ] || here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
        if [ -n "$here" ] && [ -f "$here/sitl/fly.py" ]; then SIM=$here; else SIM=$HOME/wingflight-sim; fi
    fi
    if [ "$WINDOWS" = 1 ]; then
        SIM=$(cygpath -u "$SIM")       # the tools are quickstart.ps1's job
    else
        need_tools
    fi
    mkdir -p "$SIM"
    SIM=$(cd "$SIM" && pwd)
    WORK=$SIM/work FW=$SIM/work/firmware
    ELF=$FW/obj/main/wingflight_SITL.elf

    get_simulator
    mkdir -p "$WORK"
    get_firmware
    build_firmware
    get_python

    say "Ready"
    [ "$start" = 1 ] || return 0
    echo "Starting the simulator. Ctrl-C here ends it."
    exec "$PYTHON" -s "$SIM/sitl/fly.py" "$ELF" ${FLY_ARGS[@]+"${FLY_ARGS[@]}"}
}

# at the end and in one line: bash has read all of the script before anything changes it
main "$@"; exit
