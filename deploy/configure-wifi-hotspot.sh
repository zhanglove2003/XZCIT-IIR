#!/usr/bin/env bash
set -euo pipefail

IFS= read -r hotspot_password
if [ "${#hotspot_password}" -lt 8 ] || [ "${#hotspot_password}" -gt 63 ]; then
    printf '热点密码长度必须为 8 至 63 位\n' >&2
    exit 1
fi
ssid=$(hostname)
if [ -z "$ssid" ] || [ "${#ssid}" -gt 32 ]; then
    printf '主机名不能用作 Wi-Fi 名称：%s\n' "$ssid" >&2
    exit 1
fi
if [ "$(nmcli -g GENERAL.TYPE device show wlan0)" != wifi ]; then
    printf '找不到 wlan0 无线设备\n' >&2
    exit 1
fi
profiles=$(nmcli -g NAME connection show)
if printf '%s\n' "$profiles" | grep -Fxq 'iir-fallback-hotspot'; then
    printf '热点配置 iir-fallback-hotspot 已存在，请先检查\n' >&2
    exit 1
fi

nmcli connection add type wifi ifname wlan0 con-name iir-fallback-hotspot \
    ssid "$ssid" 802-11-wireless.mode ap 802-11-wireless.band bg \
    802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.proto rsn \
    802-11-wireless-security.psk "$hotspot_password" \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority -999

printf '热点配置已创建：SSID=%s，网关=10.42.0.1\n' "$ssid"
