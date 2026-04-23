"""Send a LoRaWAN downlink via RAK7268V2 built-in MQTT broker.

Publishes to the application-level downlink topic on the gateway's MQTT broker.
The gateway then schedules the frame in the next Class-A RX1/RX2 window after
the device's next uplink.

Topic: application/{appName}/device/{devEUI}/tx
Payload:
  {
    "confirmed": false,
    "fPort": 10,
    "data": "<base64>"        // binary payload
  }

Usage::

    # send text to device in app RF_TEST
    python downlink.py --host 192.168.0.83 --app RF_TEST \\
        --dev-eui ac1f09fffe1e41f4 --fport 10 "hello robot"

    # send hex payload, confirmed
    python downlink.py --host 192.168.0.83 --app RF_TEST \\
        --dev-eui ac1f09fffe1e41f4 --fport 10 --hex --confirmed DEADBEEF

    # watch for ack after sending
    python downlink.py --host 192.168.0.83 --app RF_TEST \\
        --dev-eui ac1f09fffe1e41f4 --fport 10 --wait-ack "ping"
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import time

import paho.mqtt.client as mqtt
from rich.console import Console

console = Console()

_ack_received: bool = False
_pub_done: bool = False


def _on_connect(client: mqtt.Client, ud: dict, _flags, rc, *_) -> None:
    if rc != 0:
        console.print(f'[red]Connect failed: rc={rc}[/red]')
        return
    # subscribe to ack topic for confirmation
    ack_topic = ud.get('ack_topic', '')
    if ack_topic:
        client.subscribe(ack_topic, qos=1)
        console.print(f'[dim]subscribed ack topic: {ack_topic}[/dim]')


def _on_message(_client, _ud, msg: mqtt.MQTTMessage) -> None:
    global _ack_received
    topic = msg.topic
    try:
        payload = json.loads(msg.payload.decode('utf-8'))
    except Exception:
        payload = msg.payload.decode('utf-8', errors='replace')

    console.print(f'\n[green]ACK received[/green]  topic=[dim]{topic}[/dim]')
    if isinstance(payload, dict):
        for k, v in payload.items():
            console.print(f'  [cyan]{k}[/cyan]: {v}')
    else:
        console.print(f'  {payload}')
    _ack_received = True


def _on_publish(_client, _ud, mid, *_) -> None:
    global _pub_done
    _pub_done = True


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Send LoRaWAN downlink via RAK7268V2 MQTT broker',
    )
    parser.add_argument('message',
                        help='Text to send (or hex string if --hex)')
    parser.add_argument('--host',    default=os.environ.get('MQTT_HOST', 'localhost'),
                        help='MQTT broker host (default: localhost)')
    parser.add_argument('--port',    type=int, default=int(os.environ.get('MQTT_PORT', '1883')))
    parser.add_argument('--username', default=os.environ.get('MQTT_USERNAME', ''))
    parser.add_argument('--password', default=os.environ.get('MQTT_PASSWORD', ''))
    parser.add_argument('--app',     required=True,
                        help='Application name (e.g. RF_TEST)')
    parser.add_argument('--dev-eui', required=True,
                        help='Device EUI, 16 hex chars (e.g. ac1f09fffe1e41f4)')
    parser.add_argument('--fport',   type=int, default=10,
                        help='LoRaWAN fPort 1..223 (default: 10)')
    parser.add_argument('--hex',     action='store_true', dest='is_hex',
                        help='Treat message as hex string')
    parser.add_argument('--confirmed', action='store_true',
                        help='Request confirmed downlink (device sends ack)')
    parser.add_argument('--wait-ack', action='store_true',
                        help='Wait up to 120 s for gateway/device ack after send')
    parser.add_argument('--gw-eui',
                        help='Gateway EUI for ack topic (auto-detected if omitted)')
    args = parser.parse_args()

    if not 1 <= args.fport <= 223:
        console.print('[red]--fport must be 1..223[/red]')
        sys.exit(1)

    dev_eui = args.dev_eui.lower().replace(':', '').replace('-', '')

    # Build payload
    if args.is_hex:
        try:
            raw = bytes.fromhex(args.message)
        except ValueError:
            console.print(f'[red]Invalid hex:[/red] {args.message}')
            sys.exit(1)
    else:
        raw = args.message.encode('utf-8')

    data_b64 = base64.b64encode(raw).decode('ascii')

    body = {
        'confirmed': args.confirmed,
        'fPort':     args.fport,
        'data':      data_b64,
    }

    # Topics
    dl_topic  = f'application/{args.app}/device/{dev_eui}/tx'
    ack_topic = f'gateway/{args.gw_eui}/ack' if args.gw_eui else ''

    console.print(
        f'[cyan]Broker:[/cyan]  {args.host}:{args.port}\n'
        f'[cyan]Topic:[/cyan]   {dl_topic}\n'
        f'[cyan]Payload:[/cyan] {raw.hex().upper()}  ({len(raw)} bytes)\n'
        f'[cyan]fPort:[/cyan]   {args.fport}  '
        f'[cyan]confirmed:[/cyan] {args.confirmed}'
    )

    userdata = {'ack_topic': ack_topic}
    client = mqtt.Client(
        client_id=f'lora-dl-{os.getpid()}',
        protocol=mqtt.MQTTv311,
        userdata=userdata,
    )
    if args.username:
        client.username_pw_set(args.username, args.password or None)

    client.on_connect = _on_connect
    client.on_message = _on_message
    client.on_publish = _on_publish

    try:
        client.connect(args.host, args.port, keepalive=10)
        client.loop_start()

        # Wait for connection
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if client.is_connected():
                break
            time.sleep(0.05)
        else:
            console.print('[red]Connection timeout.[/red]')
            sys.exit(1)

        # Publish
        info = client.publish(dl_topic, json.dumps(body), qos=1)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not _pub_done:
            time.sleep(0.05)

        if _pub_done:
            console.print(f'[green]Published.[/green]  mid={info.mid}')
        else:
            console.print('[yellow]Published (no on_publish confirmation).[/yellow]')

        # Wait for ack
        if args.wait_ack:
            if not ack_topic:
                console.print(
                    '[yellow]--wait-ack requires --gw-eui to subscribe to '
                    'gateway/{eui}/ack topic.[/yellow]\n'
                    '[dim]You can find the gateway EUI in the RAK7268V2 web UI or '
                    'from recv.py output (gatewayID field).[/dim]'
                )
            else:
                console.print(
                    f'[dim]Waiting up to 120 s for ack on {ack_topic}...[/dim]\n'
                    '[dim](Class A: ack arrives after device\'s next uplink)[/dim]'
                )
                deadline = time.monotonic() + 120.0
                while time.monotonic() < deadline and not _ack_received:
                    time.sleep(0.1)
                if not _ack_received:
                    console.print('[yellow]No ack received within 120 s.[/yellow]')

    except KeyboardInterrupt:
        console.print('\n[dim]Cancelled.[/dim]')
    except Exception as exc:
        console.print(f'[red]{exc}[/red]')
        sys.exit(1)
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == '__main__':
    main()
