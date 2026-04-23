"""RAK3172 dongle setup CLI.

Reads configuration from a connected RAK3172 USB dongle via AT commands and
renders a ready-to-use transponder.yaml. Mirrors the /setup page of the
operator dashboard but runs entirely in the terminal.

Usage::

    # Interactive port selection, print YAML to stdout
    python dongle_setup.py

    # Specify port, save YAML to file
    python dongle_setup.py --port COM9 --output transponder.yaml

    # Save directly to the config directory
    python dongle_setup.py --port COM9 \\
        --output ../../src/lora_transponder/config/transponder.yaml
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from rich.console import Console
from rich.panel import Panel
from rich.progress import Progress, SpinnerColumn, TextColumn
from rich.table import Table
from rich import print as rprint

import dongle as _dongle

console = Console()


def _pick_port_interactive(ports: list[dict[str, str]]) -> str:
    """Print port list and prompt the user to pick one."""
    if not ports:
        console.print('[red]No serial ports detected.[/red]')
        console.print('Plug in the RAK3172 dongle and try again.')
        sys.exit(1)

    tbl = Table(title='Available Serial Ports', box=None, show_header=True, header_style='bold cyan')
    tbl.add_column('#', style='dim', width=3)
    tbl.add_column('Device', style='bold')
    tbl.add_column('Description')
    tbl.add_column('HWID', style='dim')
    for i, p in enumerate(ports, 1):
        tbl.add_row(str(i), p['device'], p['description'], p['hwid'])
    console.print(tbl)

    while True:
        raw = console.input(
            f'\n[cyan]Select port [1-{len(ports)}][/cyan] (or type device path): '
        ).strip()
        if not raw:
            continue
        try:
            idx = int(raw) - 1
            if 0 <= idx < len(ports):
                return ports[idx]['device']
        except ValueError:
            return raw  # user typed a device path directly


def _render_info_table(info: _dongle.DongleInfo) -> Table:
    nm_map = {0: 'P2P', 1: 'LoRaWAN'}
    jm_map = {0: 'ABP', 1: 'OTAA'}

    def _joined_str(v: bool | None) -> str:
        if v is True:
            return '[green]joined[/green]'
        if v is False:
            return '[yellow]not joined[/yellow]'
        return '[dim]—[/dim]'

    rows: list[tuple[str, str]] = [
        ('Device EUI',    info.dev_eui or '[dim]—[/dim]'),
        ('Join EUI',      info.join_eui or '[dim]—[/dim]'),
        ('App Key',       info.app_key or '[dim]—[/dim]'),
        ('Band',          (f'{info.band_name} ({info.band})' if info.band_name else str(info.band)) if info.band is not None else '[dim]—[/dim]'),
        ('Datarate',      str(info.datarate) if info.datarate is not None else '[dim]—[/dim]'),
        ('Class',         info.device_class or '[dim]—[/dim]'),
        ('Network mode',  nm_map.get(info.network_mode, str(info.network_mode)) if info.network_mode is not None else '[dim]—[/dim]'),
        ('Join mode',     jm_map.get(info.join_mode, str(info.join_mode)) if info.join_mode is not None else '[dim]—[/dim]'),
        ('Joined',        _joined_str(info.joined)),
        ('TX Power',      str(info.tx_power) if info.tx_power is not None else '[dim]—[/dim]'),
        ('Firmware',      info.firmware or '[dim]—[/dim]'),
    ]

    tbl = Table(box=None, show_header=False, padding=(0, 2))
    tbl.add_column('Field', style='bold cyan', width=16)
    tbl.add_column('Value')
    for label, val in rows:
        tbl.add_row(label, val)
    return tbl


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Read RAK3172 dongle config and generate transponder.yaml',
    )
    parser.add_argument('--port', help='Serial port (e.g. COM9 or /dev/ttyUSB0)')
    parser.add_argument('--baud', type=int, default=115200, help='Baud rate (default: 115200)')
    parser.add_argument(
        '--output', '-o',
        help='Write transponder.yaml to this file (default: print to stdout)',
    )
    args = parser.parse_args()

    # --- port selection ---------------------------------------------------------
    port = args.port
    if not port:
        with console.status('Scanning serial ports…', spinner='dots'):
            ports = _dongle.list_ports()
        port = _pick_port_interactive(ports)

    # --- read dongle ------------------------------------------------------------
    console.print()
    with Progress(
        SpinnerColumn(),
        TextColumn('[progress.description]{task.description}'),
        transient=True,
        console=console,
    ) as progress:
        progress.add_task(f'Reading {port} via AT commands (~3 s)…', total=None)
        info = _dongle.read_device_info(port, baud=args.baud)

    # --- display results --------------------------------------------------------
    console.print(Panel(_render_info_table(info), title=f'[bold]RAK3172 @ {port}[/bold]', expand=False))

    if info.errors:
        console.print()
        console.print('[yellow]Warnings / partial failures:[/yellow]')
        for err in info.errors:
            console.print(f'  [red]•[/red] {err}')

    # --- YAML output ------------------------------------------------------------
    yaml_text = _dongle.render_yaml(info)
    console.print()

    if args.output:
        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(yaml_text, encoding='utf-8')
        console.print(f'[green]transponder.yaml saved →[/green] {out_path.resolve()}')
        console.print('[dim]Fill in join_eui and app_key with the values registered in ChirpStack.[/dim]')
    else:
        console.print('[bold cyan]transponder.yaml[/bold cyan] [dim](stdout: pipe or redirect to save)[/dim]')
        console.print()
        sys.stdout.write(yaml_text)


if __name__ == '__main__':
    main()
