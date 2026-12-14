#!/bin/bash
set -e
cd -- "$(dirname -- "$0")"

if [[ ! -x "$HOME/miniconda3/envs/ROBAFIS/bin/python" ]]; then
    printf 'The ROBAFIS Conda Python environment is missing. See the README for setup.\n' >&2
    exit 1
fi
if (( $# > 1 )) || [[ $# == 1 && "$1" != --configure ]]; then
    printf 'Usage: %s [--configure]\n' "$0" >&2
    exit 2
fi

settings_directory="$HOME/Library/Application Support/ColonyAFIS"
settings="$settings_directory/robot-serial.conf"
serial_device=
baud=
placement=

valid_settings() {
    [[ "$serial_device" == /dev/cu.?* && "$serial_device" != /dev/cu.Bluetooth-Incoming-Port &&
       "$baud" =~ ^[1-9][0-9]{0,8}$ ]] || return 1
    case "$placement" in
        y-first|south-y-first|west|south|observation) return 0 ;;
        *) return 1 ;;
    esac
}

if [[ -r "$settings" ]]; then
    {
        IFS= read -r serial_device
        IFS= read -r baud
        IFS= read -r placement
    } < "$settings" || serial_device=
fi

if [[ "${1:-}" == --configure ]] || ! valid_settings; then
    printf 'Pair the robot first and use the outgoing serial device and baud confirmed by the firmware team.\n'
    read -r -p "Robot serial device [${serial_device:-/dev/cu.…}]: " entered_device
    read -r -p "Firmware baud rate [${baud:-required}]: " entered_baud
    read -r -p "Placement [${placement:-y-first}]: " entered_placement
    serial_device=${entered_device:-$serial_device}
    baud=${entered_baud:-$baud}
    placement=${entered_placement:-${placement:-y-first}}
    if ! valid_settings || [[ ! -c "$serial_device" ]]; then
        printf 'Use the paired robot’s existing /dev/cu.* device, a positive baud rate, and y-first, south-y-first, west, south, or observation.\n' >&2
        exit 1
    fi

    umask 077
    mkdir -p "$settings_directory"
    temporary=$(mktemp "$settings_directory/.robot-serial.XXXXXX")
    trap 'rm -f -- "$temporary"' EXIT
    printf '%s\n' "$serial_device" "$baud" "$placement" > "$temporary"
    mv -f -- "$temporary" "$settings"
    trap - EXIT
fi

printf 'Opening the Governor for %s at %s baud (%s). Start is manual.\n' "$serial_device" "$baud" "$placement"
exec "./Open Governor.command" --supervised --serial "$serial_device" --baud "$baud" --self-test "$placement"
