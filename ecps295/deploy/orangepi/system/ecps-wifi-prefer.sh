#!/bin/sh
# 2026-12-02 (ECPS295): in the field the Pi stuck to weak UCI-WiFi (-75..-80 dBm) and the console link dropped
# (in control, console lost 5 s = RTL). netplan cannot set priorities, so at boot: the phone hotspot gets the
# highest wpa_supplicant priority and every network scans in the background (bgscan), so the Pi moves to the
# hotspot as soon as it is visible. Runtime only (the netplan-generated config is not changed).
# the hotspot SSID lives on the Pi only (the repository is public): /etc/ecps295/hotspot_ssid, one line
HOTSPOT=$(head -n 1 /etc/ecps295/hotspot_ssid 2>/dev/null)
if [ -z "$HOTSPOT" ]; then logger -t ecps-wifi-prefer "no /etc/ecps295/hotspot_ssid: nothing to do"; exit 0; fi
for i in $(seq 1 30); do wpa_cli -i wlan0 ping >/dev/null 2>&1 && break; sleep 1; done
wpa_cli -i wlan0 list_networks | tail -n +2 | while IFS="	" read -r id ssid rest; do
  [ -n "$id" ] || continue
  if [ "$ssid" = "$HOTSPOT" ]; then
    wpa_cli -i wlan0 set_network "$id" priority 100 >/dev/null
  else
    wpa_cli -i wlan0 set_network "$id" priority 0 >/dev/null
  fi
  wpa_cli -i wlan0 set_network "$id" bgscan "\"simple:30:-65:120\"" >/dev/null
done
logger -t ecps-wifi-prefer "hotspot $HOTSPOT priority 100, bgscan simple:30:-65:120 on all networks"
# bgscan only starts on the next association: if we are not on the hotspot, scan and reassociate once (the selection
# then takes the hotspot when it is visible, otherwise the same network again; a few seconds without Wi-Fi at boot)
cur=$(iw dev wlan0 link 2>/dev/null | sed -n "s/^[[:space:]]*SSID: //p")
if [ "$cur" != "$HOTSPOT" ]; then
  wpa_cli -i wlan0 scan >/dev/null; sleep 6; wpa_cli -i wlan0 reassociate >/dev/null
  logger -t ecps-wifi-prefer "was on \"$cur\": rescanned and reassociated"
fi
