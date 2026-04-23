"""Minimal RAK3172 LoRaWAN AT-command driver.

Covers the subset needed for OTAA join, unconfirmed uplink, and downlink
RX-window listening in KR920 Class A. Commands follow the RAK3172 AT
Command Manual (RUI3 firmware).
"""

from __future__ import annotations

import logging
import re
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional

import serial


log = logging.getLogger(__name__)


class Band(IntEnum):
    EU868 = 4
    KR920 = 6
    US915 = 5
    AS923 = 8


class Rak3172Error(RuntimeError):
    pass


@dataclass
class Rak3172Config:
    dev_eui: str
    join_eui: str
    app_key: str
    band: Band = Band.KR920
    tx_datarate: int = 3  # KR920 DR3 = SF9BW125, balance of range/airtime
    confirmed: bool = False


@dataclass
class DownlinkRx:
    """One downlink frame received from the network server."""
    fport: int
    payload: bytes
    rssi: Optional[int] = None
    snr: Optional[float] = None
    rx_window: Optional[int] = None  # 1 or 2

    def hex(self) -> str:
        return self.payload.hex().upper()


# RUI3 emits downlink events in a few shapes depending on firmware revision.
#   +EVT:RX_1:-95:7.5:UNICAST:10:DEADBEEF     (detailed, colon-separated)
#   +EVT:RX_2,-92,5,UNICAST,10,DEADBEEF       (detailed, comma-separated)
#   +EVT:RX,10,-90,8,DEADBEEF                 (terse: port,rssi,snr,hex)
_RX_DETAILED_RE = re.compile(
    r'^\+EVT:RX_(?P<win>[12])[:,]'
    r'(?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?:UNICAST|MULTICAST)[:,]'
    r'(?P<port>\d+)[:,](?P<hex>[0-9A-Fa-f]+)$'
)
_RX_TERSE_RE = re.compile(
    r'^\+EVT:RX[:,]'
    r'(?P<port>\d+)[:,](?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?P<hex>[0-9A-Fa-f]+)$'
)


def parse_rx_event(line: str) -> Optional[DownlinkRx]:
    """Parse a +EVT:RX_x line into DownlinkRx; returns None if not a match."""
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
                rx_window=int(m.group('win')) if 'win' in m.groupdict() and m.group('win') else None,
            )
        except ValueError:
            return None
    return None


class Rak3172:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 1.0):
        self._port = port
        self._baud = baud
        self._timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._joined = False

    # --- connection lifecycle ---

    def connect(self) -> None:
        self._ser = serial.Serial(self._port, self._baud, timeout=self._timeout)
        # Drain anything the module printed on boot.
        time.sleep(0.2)
        self._ser.reset_input_buffer()
        self._at('AT')  # probe

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    # --- low-level AT I/O ---

    def _write_line(self, line: str) -> None:
        assert self._ser is not None
        self._ser.write((line + '\r\n').encode('ascii'))
        self._ser.flush()

    def _read_until_ok(self, timeout: float) -> list[str]:
        assert self._ser is not None
        deadline = time.monotonic() + timeout
        lines: list[str] = []
        while time.monotonic() < deadline:
            raw = self._ser.readline()
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            lines.append(line)
            if line == 'OK':
                return lines
            if line.startswith('ERROR') or line.startswith('+CME ERROR'):
                raise Rak3172Error(f'module returned {line}; log={lines}')
        raise Rak3172Error(f'timeout waiting OK, received={lines}')

    def _at(self, cmd: str, timeout: Optional[float] = None) -> list[str]:
        with self._lock:
            if self._ser is None:
                raise Rak3172Error('serial not connected')
            self._ser.reset_input_buffer()
            self._write_line(cmd)
            return self._read_until_ok(timeout if timeout is not None else 3.0)

    # --- configuration ---

    def configure(self, cfg: Rak3172Config) -> None:
        self._at('AT+NWM=1')        # LoRaWAN mode (as opposed to P2P)
        self._at('AT+NJM=1')        # OTAA
        self._at(f'AT+BAND={int(cfg.band)}')
        self._at(f'AT+DEVEUI={cfg.dev_eui}')
        self._at(f'AT+APPEUI={cfg.join_eui}')
        self._at(f'AT+APPKEY={cfg.app_key}')
        self._at('AT+CLASS=A')
        self._at(f'AT+DR={cfg.tx_datarate}')
        self._at(f'AT+CFM={1 if cfg.confirmed else 0}')
        # Persist to flash so we survive power cycles.
        self._at('ATC+NVM=1', timeout=3.0)

    # --- join / uplink ---

    def join(self, timeout: float = 60.0) -> bool:
        """Trigger OTAA join and block until success or timeout."""
        self._at('AT+JOIN=1:0:10:8')  # start, auto-rejoin off, 10s period, 8 attempts
        deadline = time.monotonic() + timeout
        assert self._ser is not None
        while time.monotonic() < deadline:
            raw = self._ser.readline()
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            log.debug('join<- %s', line)
            if '+EVT:JOINED' in line or line == '+EVT:JOINED':
                self._joined = True
                return True
            if '+EVT:JOIN_FAILED' in line or line == '+EVT:JOIN_FAILED':
                self._joined = False
                return False
        return False

    def is_joined(self) -> bool:
        try:
            lines = self._at('AT+NJS=?')
        except Rak3172Error:
            return self._joined
        for line in lines:
            if line.endswith('=1') or line == '1':
                self._joined = True
                return True
            if line.endswith('=0') or line == '0':
                self._joined = False
                return False
        return self._joined

    def send(self, fport: int, payload: bytes, confirmed: bool = False) -> bool:
        if not 1 <= fport <= 223:
            raise ValueError('fport must be in 1..223')
        if not payload:
            raise ValueError('payload must be non-empty')
        hex_payload = payload.hex().upper()
        cmd = f'AT+{"CSEND" if confirmed else "SEND"}={fport}:{hex_payload}'
        try:
            self._at(cmd, timeout=10.0)
            return True
        except Rak3172Error as exc:
            log.warning('send failed: %s', exc)
            return False

    def read_downlinks(self, timeout: float = 6.0) -> list[DownlinkRx]:
        """Drain async +EVT:RX_x lines from the serial buffer.

        Class A opens RX1 ~1 s and RX2 ~2 s after the uplink completes; allow
        a few extra seconds for the module to print the event. Call this
        immediately after `send()` returns.
        """
        downlinks: list[DownlinkRx] = []
        deadline = time.monotonic() + timeout
        with self._lock:
            if self._ser is None:
                raise Rak3172Error('serial not connected')
            while time.monotonic() < deadline:
                raw = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode('ascii', errors='replace').strip()
                if not line:
                    continue
                log.debug('rx<- %s', line)
                if line.startswith('+EVT:RX'):
                    parsed = parse_rx_event(line)
                    if parsed is not None:
                        downlinks.append(parsed)
                # Other async events (e.g. +EVT:TX_DONE) are ignored.
        return downlinks

    def last_rssi(self) -> Optional[int]:
        try:
            lines = self._at('AT+RSSI=?')
        except Rak3172Error:
            return None
        for line in lines:
            if '=' in line:
                try:
                    return int(line.split('=')[-1])
                except ValueError:
                    return None
        return None
