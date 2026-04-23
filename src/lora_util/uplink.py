"""Send plain text (or hex) via RAK3172 LoRaWAN AT command.

Usage::

    # send text on fPort 1
    python send.py --port COM9 "hello world"

    # send hex payload on fPort 10, confirmed
    python send.py --port COM9 --fport 10 --hex --confirmed DEADBEEF

    # join first if needed, then send
    python send.py --port COM9 --join "status ok"
"""

from __future__ import annotations

import argparse
import sys
import time

import serial
from rich.console import Console

console = Console()

_EVT_DONE = {'+EVT:SEND CONFIRMED OK', '+EVT:SEND CONFIRMED FAIL',
             '+EVT:TX DONE', '+EVT:SEND OK'}


def _open(port: str, baud: int) -> serial.Serial:
    return serial.Serial(
        port, baud,
        timeout=0.1,
        dsrdtr=False,
        rtscts=False,
    )


def _query(ser: serial.Serial, cmd: str, timeout: float = 3.0) -> list[str]:
    ser.reset_input_buffer()
    ser.write((cmd + '\r\n').encode('ascii'))
    ser.flush()
    deadline = time.monotonic() + timeout
    out: list[str] = []
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('ascii', errors='replace').strip()
        if not line:
            continue
        out.append(line)
        if line == 'OK' or line.startswith('ERROR') or line.startswith('+CME ERROR'):
            break
    return out


def _extract(lines: list[str], key: str) -> str | None:
    """Return value from +KEY:VALUE or AT+KEY=VALUE response."""
    for line in lines:
        s = line.strip()
        if s.upper().startswith(f'+{key}:'.upper()):
            return s[len(key) + 2:].strip()
        if s.upper().startswith(f'AT+{key}='.upper()):
            val = s[len(key) + 4:].strip()
            if val != '?':
                return val
    return None


def check_joined(ser: serial.Serial) -> bool:
    resp = _query(ser, 'AT+NJS=?')
    val = _extract(resp, 'NJS')
    return val == '1'


def do_join(ser: serial.Serial, timeout: float = 30.0) -> bool:
    console.print('[yellow]Joining network...[/yellow]')
    _query(ser, 'AT+JOIN=1:0:8:0', timeout=3.0)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('ascii', errors='replace').strip()
        if not line:
            continue
        console.print(f'  [dim]{line}[/dim]')
        if '+EVT:JOINED' in line:
            return True
        if '+EVT:JOIN_FAILED' in line:
            return False
    return False


def send(ser: serial.Serial, fport: int, payload_hex: str, wait_evt: float = 10.0) -> bool:
    """Send AT+SEND and wait for +EVT confirmation. Returns True on success."""
    cmd = f'AT+SEND={fport}:{payload_hex}'
    resp = _query(ser, cmd, timeout=3.0)
    ok = any('OK' in l for l in resp)
    if not ok:
        console.print(f'[red]AT+SEND rejected:[/red] {resp}')
        return False

    # Wait for TX event (arrives after RX1/RX2 window closes)
    console.print('[dim]waiting for TX confirmation...[/dim]')
    deadline = time.monotonic() + wait_evt
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('ascii', errors='replace').strip()
        if not line:
            continue
        console.print(f'  [dim]{line}[/dim]')
        upper = line.upper()
        if any(e.upper() in upper for e in _EVT_DONE):
            return 'FAIL' not in upper
    return True  # OK accepted, no EVT within window (Class A normal)


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Send plain text or hex via RAK3172 AT+SEND',
    )
    parser.add_argument('message', help='Text message to send (or hex string if --hex)')
    parser.add_argument('--port', default='COM9', help='Serial port (default: COM9)')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--fport', type=int, default=1, help='LoRaWAN fPort 1..223 (default: 1)')
    parser.add_argument('--hex', action='store_true', dest='is_hex',
                        help='Treat message as hex string (e.g. DEADBEEF)')
    parser.add_argument('--confirmed', action='store_true',
                        help='Request confirmed uplink (AT+CFM=1 before send)')
    parser.add_argument('--join', action='store_true',
                        help='Join the network first if not already joined')
    parser.add_argument('--no-evt', action='store_true',
                        help='Do not wait for +EVT confirmation after send')
    args = parser.parse_args()

    if not 1 <= args.fport <= 223:
        console.print('[red]--fport must be 1..223[/red]')
        sys.exit(1)

    # Build hex payload
    if args.is_hex:
        try:
            raw_bytes = bytes.fromhex(args.message)
        except ValueError:
            console.print(f'[red]Invalid hex string:[/red] {args.message}')
            sys.exit(1)
        payload_hex = args.message.upper().replace(' ', '')
    else:
        raw_bytes = args.message.encode('utf-8')
        payload_hex = raw_bytes.hex().upper()

    console.print(f'[cyan]Port:[/cyan] {args.port}  '
                  f'[cyan]fPort:[/cyan] {args.fport}  '
                  f'[cyan]Payload:[/cyan] {payload_hex} '
                  f'([dim]{len(raw_bytes)} bytes[/dim])')

    ser = _open(args.port, args.baud)
    time.sleep(1.0)
    ser.reset_input_buffer()

    try:
        # Join if requested
        if args.join:
            if check_joined(ser):
                console.print('[green]Already joined.[/green]')
            else:
                joined = do_join(ser)
                if not joined:
                    console.print('[red]Join failed. Aborting.[/red]')
                    sys.exit(1)
                console.print('[green]Joined.[/green]')

        # Set confirmed mode
        if args.confirmed:
            _query(ser, 'AT+CFM=1')
        else:
            _query(ser, 'AT+CFM=0')

        # Send
        wait = 0.0 if args.no_evt else 10.0
        ok = send(ser, args.fport, payload_hex, wait_evt=wait)
        if ok:
            console.print('[green]Sent.[/green]')
        else:
            console.print('[red]Send failed.[/red]')
            sys.exit(1)
    finally:
        ser.close()


if __name__ == '__main__':
    main()
