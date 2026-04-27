#!/usr/bin/env bash
set -euo pipefail

# hotspot_watchdog.sh
# Checks whether a Wi-Fi AP (hotspot) connection is active.
# If not active, tries to bring up an AP profile via NetworkManager.
#
# Optional env vars:
#   HOTSPOT_CONN_NAME="MyHotspot"           # specific NM connection profile name
#   HOTSPOT_CONN_NAMES="AP1,AP2,AP3"        # preferred profiles (order matters)
#   WIFI_IFACE="wlan0"                      # interface to monitor/recover

LOG_TAG="hotspot-watchdog"
HOTSPOT_CONN_NAME="${HOTSPOT_CONN_NAME:-}"
HOTSPOT_CONN_NAMES="${HOTSPOT_CONN_NAMES:-}"
WIFI_IFACE="${WIFI_IFACE:-}"

log() {
    local msg="$1"
    echo "[$LOG_TAG] $msg"
    logger -t "$LOG_TAG" -- "$msg" || true
}

need_cmd() {
    command -v "$1" >/dev/null 2>&1 || {
        log "missing command: $1"
        exit 1
    }
}

wifi_radio_on() {
    local state
    state="$(nmcli -t -f WIFI radio 2>/dev/null || echo disabled)"
    [[ "$state" == "enabled" ]]
}

profile_iface() {
    local name="$1"
    nmcli -g connection.interface-name connection show "$name" 2>/dev/null || true
}

profile_mode() {
    local name="$1"
    nmcli -g 802-11-wireless.mode connection show "$name" 2>/dev/null || true
}

profile_priority() {
    local name="$1"
    nmcli -g connection.autoconnect-priority connection show "$name" 2>/dev/null || echo 0
}

active_ap_connection() {
    local name mode ifname
    while IFS= read -r name; do
        [[ -z "$name" ]] && continue
        mode="$(profile_mode "$name")"
        if [[ "$mode" != "ap" ]]; then
            continue
        fi

        ifname="$(profile_iface "$name")"
        if [[ -n "$WIFI_IFACE" && "$ifname" != "$WIFI_IFACE" ]]; then
            continue
        fi

        echo "$name"
        return 0
    done < <(nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless" {print $1}')
    return 1
}

has_profile() {
    local name="$1"
    nmcli -t -f NAME connection show | grep -Fxq "$name"
}

pick_from_preferred_list() {
    local names="$1"
    local item mode ifname

    IFS=',' read -r -a arr <<< "$names"
    for item in "${arr[@]}"; do
        item="$(echo "$item" | awk '{$1=$1};1')"
        [[ -z "$item" ]] && continue
        has_profile "$item" || continue

        mode="$(profile_mode "$item")"
        [[ "$mode" == "ap" ]] || continue

        ifname="$(profile_iface "$item")"
        if [[ -n "$WIFI_IFACE" && "$ifname" != "$WIFI_IFACE" ]]; then
            continue
        fi

        echo "$item"
        return 0
    done
    return 1
}

find_ap_profile() {
    local name mode ifname prio
    local best_name=""
    local best_prio="-999999"

    while IFS= read -r name; do
        [[ -z "$name" ]] && continue
        mode="$(profile_mode "$name")"
        [[ "$mode" == "ap" ]] || continue

        ifname="$(profile_iface "$name")"
        if [[ -n "$WIFI_IFACE" && "$ifname" != "$WIFI_IFACE" ]]; then
            continue
        fi

        prio="$(profile_priority "$name")"
        [[ -z "$prio" ]] && prio=0
        if (( prio > best_prio )); then
            best_prio="$prio"
            best_name="$name"
        fi
    done < <(nmcli -t -f NAME,TYPE connection show | awk -F: '$2=="802-11-wireless" {print $1}')

    if [[ -n "$best_name" ]]; then
        echo "$best_name"
        return 0
    fi

    return 1
}

bring_up_hotspot() {
    local conn_name="$1"

    if [[ -n "$WIFI_IFACE" ]]; then
        nmcli connection up "$conn_name" ifname "$WIFI_IFACE" >/dev/null
    else
        nmcli connection up "$conn_name" >/dev/null
    fi
}

main() {
    need_cmd nmcli
    need_cmd awk
    need_cmd logger

    if ! wifi_radio_on; then
        log "Wi-Fi radio is off. Turning it on."
        nmcli radio wifi on >/dev/null
    fi

    local active_ap
    active_ap="$(active_ap_connection || true)"
    if [[ -n "$active_ap" ]]; then
        log "hotspot is healthy: $active_ap"
        exit 0
    fi

    local target=""
    if [[ -n "$HOTSPOT_CONN_NAME" ]]; then
        target="$HOTSPOT_CONN_NAME"
    elif [[ -n "$HOTSPOT_CONN_NAMES" ]]; then
        target="$(pick_from_preferred_list "$HOTSPOT_CONN_NAMES" || true)"
        if [[ -z "$target" ]]; then
            log "preferred hotspot profiles not found/usable: ${HOTSPOT_CONN_NAMES}"
        fi
    fi

    if [[ -z "$target" ]]; then
        target="$(find_ap_profile || true)"
    fi

    if [[ -n "$WIFI_IFACE" ]]; then
        log "watchdog scope interface: ${WIFI_IFACE}"
    else
        log "watchdog scope interface: any"
    fi

    if [[ -z "$target" ]]; then
        log "no AP profile found. Create one with: nmcli device wifi hotspot"
        exit 0
    fi

    log "hotspot is down. Trying to recover with profile: $target"
    if ! bring_up_hotspot "$target"; then
        log "failed to bring up hotspot profile: $target"
        exit 1
    fi

    active_ap="$(active_ap_connection || true)"
    if [[ -n "$active_ap" ]]; then
        log "recovery successful: $active_ap"
        exit 0
    fi

    log "recovery command ran, but AP is still not active"
    exit 1
}

main "$@"
