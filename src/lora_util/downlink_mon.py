"""RAK3172 downlink monitor — watches serial port for +EVT:RX events.

When the gateway sends a downlink, the RAK3172 (Class A) receives it in the
RX1 window (~1 s) or RX2 window (~2 s) immediately after the next uplink.
This script keeps the serial port open and prints each received downlink frame.

Usage::

    # Basic: watch COM9
    python downlink_mon.py --port COM9

    # After sending a downlink via downlink.py, trigger an uplink to open RX:
    python uplink.py --port COM9 "trigger"
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

import serial
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

console = Console()

# ---- RX event parsers (mirrored from rak3172_at.py) -------------------------

_RX_DETAILED_RE = re.compile(
    r'^\+EVT:RX_(?P<win>[12C])[:,]'
    r'(?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?:UNICAST|MULTICAST)[:,]'
    r'(?P<port>\d+)[:,](?P<hex>[0-9A-Fa-f]+)$'
)
_RX_TERSE_RE = re.compile(
    r'^\+EVT:RX[:,]'
    r'(?P<port>\d+)[:,](?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?P<hex>[0-9A-Fa-f]+)$'
)


@dataclass
class DownlinkRx:
    fport: int
    payload: bytes
    rssi: Optional[int] = None
    snr: Optional[float] = None
    rx_window: Optional[str] = None  # '1', '2', or 'C'

    def hex(self) -> str:
        return self.payload.hex().upper()


def parse_rx_event(line: str) -> Optional[DownlinkRx]:
    s = line.strip()
    for regex in (_RX_DETAILED_RE, _RX_TERSE_RE):
        m = regex.match(s)
        if not m:
            continue
        hex_str = m.group('hex')
        if len(hex_str) % 2 != 0:
            return None
        try:
            return DownlinkRx(
                fport=int(m.group('port')),
                payload=bytes.fromhex(hex_str),
                rssi=int(m.group('rssi')),
                snr=float(m.group('snr')),
                rx_window=m.group('win') if 'win' in m.groupdict() and m.group('win') else None,
            )
        except ValueError:
            return None
    return None


# ---- display ----------------------------------------------------------------

def _fmt_downlink(rx: DownlinkRx) -> None:
    tbl = Table(box=None, show_header=False, padding=(0, 1))
    tbl.add_column('k', style='cyan', width=12)
    tbl.add_column('v')

    win_str = f'RX{rx.rx_window}' if rx.rx_window else '?'
    tbl.add_row('RX window', win_str)
    tbl.add_row('fPort',     str(rx.fport))
    tbl.add_row('RSSI/SNR',  f'{rx.rssi} dBm  /  SNR {rx.snr} dB'
                              if rx.rssi is not None else '?')
    tbl.add_row('hex',       rx.hex())
    tbl.add_row('bytes',     str(len(rx.payload)))

    # Try UTF-8 text decode
    try:
        text = rx.payload.decode('utf-8')
        if text.isprintable():
            tbl.add_row('text', text)
    except Exception:
        pass

    ts = datetime.now().strftime('%H:%M:%S')
    console.print(Panel(
        tbl,
        title=f'[bold green]downlink received[/bold green]  [dim]{ts}[/dim]',
        expand=False,
        border_style='green',
    ))


# ---- main -------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description='Monitor RAK3172 serial port for incoming downlink frames',
    )
    parser.add_argument('--port', default='COM9',
                        help='Serial port (default: COM9)')
    parser.add_argument('--baud', type=int, default=115200)
    args = parser.parse_args()

    console.print(
        f'Monitoring [cyan]{args.port}[/cyan] @ {args.baud} baud  '
        f'[dim](Ctrl+C to stop)[/dim]\n'
        f'[dim]Waiting for +EVT:RX — trigger an uplink to open the RX window.[/dim]\n'
    )

    try:
        ser = serial.Serial(
            args.port, args.baud,
            timeout=0.1,
            dsrdtr=False,
            rtscts=False,
        )
    except serial.SerialException as exc:
        console.print(f'[red]Cannot open {args.port}: {exc}[/red]')
        sys.exit(1)

    try:
        time.sleep(0.5)
        ser.reset_input_buffer()

        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue

            ts = datetime.now().strftime('%H:%M:%S')

            # Downlink received
            rx = parse_rx_event(line)
            if rx is not None:
                _fmt_downlink(rx)
                continue

            # Known async events — show dimly
            if line.startswith('+EVT:') or line.startswith('AT+'):
                console.print(f'[dim]{ts}  {line}[/dim]')
                continue

            # Everything else (echoes, OK, errors) — show dimly
            console.print(f'[dim]{ts}  {line}[/dim]')

    except KeyboardInterrupt:
        console.print('\n[dim]Stopped.[/dim]')
    finally:
        ser.close()


if __name__ == '__main__':
    main()
