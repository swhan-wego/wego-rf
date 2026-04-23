"""Enqueue a LoRaWAN downlink for the robot via ChirpStack MQTT.

Class A delivers downlinks only in the RX1/RX2 window after the next
uplink, so latency depends on `tx_interval_s` on the robot side.

Usage:
    ros2 run lora_transponder downlink_cli \
        --app-id <uuid> --dev-eui <16hex> --port 10 --hex DEADBEEF

Watch the robot side:
    ros2 topic echo /robot/lora_downlink_rx
"""

from __future__ import annotations

import argparse
import base64
import json
import sys
import time
import uuid

import paho.mqtt.client as mqtt


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description='Enqueue a LoRaWAN downlink via ChirpStack MQTT')
    p.add_argument('--mqtt-host', default='localhost')
    p.add_argument('--mqtt-port', type=int, default=1883)
    p.add_argument('--mqtt-username', default='')
    p.add_argument('--mqtt-password', default='')
    p.add_argument('--app-id', required=True, help='ChirpStack application UUID (from web UI)')
    p.add_argument('--dev-eui', required=True, help='16-hex DevEUI of the target device')
    p.add_argument('--port', type=int, default=10, help='LoRaWAN fPort (1..223)')
    p.add_argument('--confirmed', action='store_true', help='Request confirmed downlink')
    payload = p.add_mutually_exclusive_group(required=True)
    payload.add_argument('--hex', help='Payload as hex string, e.g. DEADBEEF')
    payload.add_argument('--text', help='Payload as ASCII text')
    return p.parse_args(argv)


def build_command(args: argparse.Namespace) -> dict:
    if args.hex is not None:
        raw = bytes.fromhex(args.hex)
    elif args.text is not None:
        raw = args.text.encode('utf-8')
    else:
        raise ValueError('either --hex or --text must be supplied')
    if not 1 <= args.port <= 223:
        raise ValueError('--port must be in 1..223')
    if not raw:
        raise ValueError('payload must be non-empty')
    return {
        'devEui': args.dev_eui.lower(),
        'confirmed': args.confirmed,
        'fPort': args.port,
        'data': base64.b64encode(raw).decode('ascii'),
    }


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        body = build_command(args)
    except ValueError as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2

    topic = f'application/{args.app_id}/device/{args.dev_eui.lower()}/command/down'

    client = mqtt.Client(client_id=f'wego-downlink-{uuid.uuid4().hex[:8]}')
    if args.mqtt_username:
        client.username_pw_set(args.mqtt_username, args.mqtt_password or None)

    publish_done = {'rc': None}

    def _on_publish(_c, _u, _mid):
        publish_done['rc'] = 0

    client.on_publish = _on_publish
    client.connect(args.mqtt_host, args.mqtt_port, keepalive=15)
    client.loop_start()

    info = client.publish(topic, json.dumps(body), qos=1)
    info.wait_for_publish(timeout=5.0)

    deadline = time.monotonic() + 5.0
    while publish_done['rc'] is None and time.monotonic() < deadline:
        time.sleep(0.05)

    client.loop_stop()
    client.disconnect()

    if publish_done['rc'] != 0:
        print('error: MQTT publish did not complete in time', file=sys.stderr)
        return 1

    print(f'enqueued downlink port={args.port} bytes={len(base64.b64decode(body["data"]))} '
          f'to {args.dev_eui}; topic={topic}')
    print('the robot will receive it after its next uplink (Class A RX window).')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
