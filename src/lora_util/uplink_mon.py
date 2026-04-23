"""LoRaWAN uplink receiver — subscribes to RAK7268V2 MQTT and displays frames.

RAK7268V2 built-in LoRa server publishes uplinks on two topic patterns:
  application/{appName}/device/{devEUI}/rx
  loranet/application/{appName}/device/{devEUI}/rx   (duplicate, same payload)

System health topics (lastfbinfo, sd_health_info, /system/...) are dimmed.

Usage::

    python recv.py --host 192.168.0.83
    python recv.py --host 192.168.0.83 --no-system   # hide system topics
    python recv.py --host 192.168.0.83 --topic "application/#"
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import struct
import sys
import time
from datetime import datetime

import paho.mqtt.client as mqtt
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

console = Console()

_SEEN_FCNTS: dict[str, int] = {}   # devEUI -> last fCnt (dedup loranet/ mirror)

# Topics that are RAK internal system noise
_SYSTEM_PREFIXES = (
    'system/', '/system/', 'sd_check_health/', 'sd_health_info',
    'system/lastfbinfo',
)


# ---- payload decoders -------------------------------------------------------

def _decode_robot_14b(raw: bytes) -> dict | None:
    if len(raw) != 14:
        return None
    try:
        lat_i, lon_i, yaw_i, alt_i, batt, status = struct.unpack('>iihhBB', raw)
        return {
            'lat':       lat_i / 1e7,
            'lon':       lon_i / 1e7,
            'yaw_deg':   yaw_i / 100.0,
            'alt_m':     alt_i / 100.0,
            'battery':   f'{batt} %',
            'moving':    bool(status & 1),
            'charging':  bool(status & 2),
            'error':     bool(status & 4),
        }
    except Exception:
        return None


def _decode_data(data_b64: str, fport: int) -> tuple[str, dict | None]:
    """Return (hex_str, decoded_dict_or_None)."""
    try:
        raw = base64.b64decode(data_b64)
    except Exception:
        return '(bad base64)', None

    hex_str = raw.hex().upper()

    # Try known codec first
    if fport == 2:
        return hex_str, _decode_robot_14b(raw)

    # Try text
    try:
        text = raw.decode('utf-8')
        if text.isprintable():
            return hex_str, {'text': text}
    except Exception:
        pass

    return hex_str, None


# ---- display ----------------------------------------------------------------

def _fmt_uplink(topic: str, env: dict) -> None:
    dev_eui = env.get('devEUI', '?')
    app     = env.get('applicationName', topic.split('/')[1] if '/' in topic else '?')
    fport   = env.get('fPort', 0)
    fcnt    = env.get('fCnt')
    dr      = env.get('txInfo', {}).get('dr')
    freq_hz = env.get('txInfo', {}).get('frequency', 0)
    freq_mhz = f'{freq_hz/1e6:.3f} MHz' if freq_hz else '?'

    rx_list = env.get('rxInfo') or []
    rssi    = max((r.get('rssi', -999) for r in rx_list), default=None)
    snr     = max((r.get('loRaSNR', r.get('snr', -99)) for r in rx_list), default=None)

    data_b64 = env.get('data', '')
    hex_str, decoded = _decode_data(data_b64, fport) if data_b64 else ('', None)

    tbl = Table(box=None, show_header=False, padding=(0, 1))
    tbl.add_column('k', style='cyan', width=12)
    tbl.add_column('v')

    tbl.add_row('App',     app)
    tbl.add_row('DevEUI',  dev_eui)
    tbl.add_row('fPort',   str(fport))
    tbl.add_row('FCnt',    str(fcnt) if fcnt is not None else '?')
    tbl.add_row('DR / Freq', f'DR{dr}  {freq_mhz}' if dr is not None else freq_mhz)
    tbl.add_row('RSSI/SNR', f'{rssi} dBm  /  SNR {snr} dB' if rssi is not None else '?')

    if decoded:
        tbl.add_row('', '')
        for k, v in decoded.items():
            tbl.add_row(f'  {k}', str(v))
    elif hex_str:
        tbl.add_row('  hex', hex_str)

    ts = datetime.now().strftime('%H:%M:%S')
    console.print(Panel(
        tbl,
        title=f'[bold green]uplink[/bold green]  [dim]{ts}[/dim]',
        expand=False,
        border_style='green',
    ))


def _fmt_system(topic: str, payload: bytes) -> None:
    ts = datetime.now().strftime('%H:%M:%S')
    try:
        body = json.dumps(json.loads(payload), separators=(',', ':'))
    except Exception:
        body = payload.decode('utf-8', errors='replace')
    console.print(f'[dim]{ts}  {topic}  {body[:120]}[/dim]')


def _fmt_generic(topic: str, payload: bytes) -> None:
    ts = datetime.now().strftime('%H:%M:%S')
    try:
        j = json.loads(payload.decode('utf-8'))
        body = json.dumps(j, indent=2, ensure_ascii=False)
    except Exception:
        body = payload.decode('utf-8', errors='replace')
    lines = body.splitlines()
    if len(lines) > 20:
        body = '\n'.join(lines[:20]) + f'\n  ... +{len(lines)-20} lines'
    console.print(Panel(body, title=f'[dim]{ts}  {topic}[/dim]', expand=False, border_style='dim'))


# ---- MQTT callbacks ---------------------------------------------------------

def _on_connect(client: mqtt.Client, ud, _flags, rc, *_) -> None:
    topic = ud['topic']
    if rc == 0:
        console.print(f'[green]Connected.[/green]  Subscribed to [yellow]{topic}[/yellow]\n')
        client.subscribe(topic, qos=1)
    else:
        console.print(f'[red]Connect failed rc={rc}[/red]')


def _on_message(_client, ud, msg: mqtt.MQTTMessage) -> None:
    topic: str   = msg.topic
    payload: bytes = msg.payload
    hide_system: bool = ud['hide_system']

    # RAK uplink: (loranet/)application/{app}/device/{eui}/rx
    parts = topic.lstrip('/').split('/')
    # normalise loranet/ prefix
    if parts and parts[0] == 'loranet':
        parts = parts[1:]

    if (len(parts) == 5
            and parts[0] == 'application'
            and parts[2] == 'device'
            and parts[4] == 'rx'):
        dev_eui = parts[3]
        try:
            env = json.loads(payload.decode('utf-8'))
        except Exception:
            _fmt_generic(topic, payload)
            return

        # Deduplicate: loranet/ and application/ carry the same packet
        fcnt = env.get('fCnt', -1)
        if _SEEN_FCNTS.get(dev_eui) == fcnt:
            return
        _SEEN_FCNTS[dev_eui] = fcnt

        _fmt_uplink(topic, env)
        return

    # System topics
    is_system = any(topic.startswith(p) or topic == p.rstrip('/') for p in _SYSTEM_PREFIXES)
    if is_system:
        if not hide_system:
            _fmt_system(topic, payload)
        return

    _fmt_generic(topic, payload)


# ---- main -------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description='Receive LoRaWAN uplinks from RAK7268V2 built-in MQTT broker',
    )
    parser.add_argument('--host',     default=os.environ.get('MQTT_HOST', 'localhost'))
    parser.add_argument('--port',     type=int, default=int(os.environ.get('MQTT_PORT', '1883')))
    parser.add_argument('--username', default=os.environ.get('MQTT_USERNAME', ''))
    parser.add_argument('--password', default=os.environ.get('MQTT_PASSWORD', ''))
    parser.add_argument('--topic',    default='#',
                        help='MQTT filter (default: # = all)')
    parser.add_argument('--no-system', action='store_true',
                        help='Hide RAK internal system/health topics')
    parser.add_argument('--keepalive', type=int, default=10)
    args = parser.parse_args()

    console.print(f'Connecting to [cyan]{args.host}:{args.port}[/cyan]  '
                  f'topic=[yellow]{args.topic}[/yellow]  '
                  f'[dim](Ctrl+C to stop)[/dim]')

    userdata = {'topic': args.topic, 'hide_system': args.no_system}
    client = mqtt.Client(
        client_id=f'lora-recv-{os.getpid()}',
        protocol=mqtt.MQTTv311,
        userdata=userdata,
    )
    if args.username:
        client.username_pw_set(args.username, args.password or None)

    client.on_connect = _on_connect
    client.on_message = _on_message

    try:
        client.connect(args.host, args.port, keepalive=args.keepalive)
        client.loop_forever()
    except KeyboardInterrupt:
        console.print('\n[dim]Stopped.[/dim]')
    except Exception as exc:
        console.print(f'[red]{exc}[/red]')
        sys.exit(1)
    finally:
        client.disconnect()


if __name__ == '__main__':
    main()
