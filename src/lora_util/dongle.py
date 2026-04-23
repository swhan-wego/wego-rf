"""Local RAK3172 dongle inspector.

Opens a serial port, probes the module with AT queries, and returns a
snapshot of the settings needed to populate `transponder.yaml`. Used by
the `/setup` page in the dashboard; also importable as a small library.

Note: the serial port is exclusive. Make sure `bridge_node` or any serial
terminal attached to the same COM port is closed before reading.
"""

from __future__ import annotations

import logging
import textwrap
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import serial
import serial.tools.list_ports

log = logging.getLogger(__name__)


BAND_NAMES: dict[int, str] = {
    0: 'EU433',
    1: 'CN470',
    2: 'RU864',
    3: 'IN865',
    4: 'EU868',
    5: 'US915',
    6: 'AU915',
    7: 'KR920',
    8: 'AS923',
    9: 'AS923-2',
    10: 'AS923-3',
    11: 'AS923-4',
}

_AT_QUERIES: list[tuple[str, str, str]] = [
    # (AT command,       response key, DongleInfo attribute)
    ('AT+DEVEUI=?',      'DEVEUI',     'dev_eui'),
    ('AT+APPEUI=?',      'APPEUI',     'join_eui'),
    ('AT+APPKEY=?',      'APPKEY',     'app_key'),
    ('AT+BAND=?',        'BAND',       'band'),
    ('AT+DR=?',          'DR',         'datarate'),
    ('AT+CLASS=?',       'CLASS',      'device_class'),
    ('AT+NWM=?',         'NWM',        'network_mode'),
    ('AT+NJM=?',         'NJM',        'join_mode'),
    ('AT+NJS=?',         'NJS',        'joined_raw'),
    ('AT+TXP=?',         'TXP',        'tx_power'),
    ('AT+VER=?',         'VER',        'firmware'),
]

_INT_FIELDS = {'band', 'datarate', 'network_mode', 'join_mode', 'tx_power'}


@dataclass
class DongleInfo:
    port: str
    dev_eui: Optional[str] = None
    join_eui: Optional[str] = None
    app_key: Optional[str] = None
    band: Optional[int] = None
    band_name: Optional[str] = None
    datarate: Optional[int] = None
    device_class: Optional[str] = None
    network_mode: Optional[int] = None  # 0=P2P, 1=LoRaWAN
    join_mode: Optional[int] = None     # 0=ABP, 1=OTAA
    joined: Optional[bool] = None
    tx_power: Optional[int] = None   # TX power index (0 = max)
    firmware: Optional[str] = None
    errors: list[str] = field(default_factory=list)

    # Temp scratch field not exposed in the API payload.
    joined_raw: Optional[str] = None


# Serial access is exclusive per-port; a global lock keeps concurrent reads
# from racing against each other.
_serial_lock = threading.Lock()


def list_ports() -> list[dict[str, str]]:
    """Return all serial ports visible to the host, newest-looking first."""
    ports = []
    for p in serial.tools.list_ports.comports():
        ports.append({
            'device': p.device,
            'description': p.description or '',
            'hwid': p.hwid or '',
        })
    # Move USB-CDC-ish entries to the top so the RAK dongle is typically first.
    ports.sort(key=lambda d: (
        'USB' not in d['description'].upper() and 'USB' not in d['hwid'].upper(),
        d['device'],
    ))
    return ports


def extract(lines: list[str], key: str) -> Optional[str]:
    """Find the value for *key* in an AT response block.

    Handles two RUI3 response formats:
    - Newer:  ``+KEY:VALUE``
    - Older:  ``AT+KEY=VALUE``  (query response mirrors the set-command form)

    The echoed query line ``AT+KEY=?`` is skipped (value would be ``?``).
    """
    colon_prefix = f'+{key}:'
    eq_prefix = f'AT+{key}='
    for line in lines:
        s = line.strip()
        if s.upper().startswith(colon_prefix.upper()):
            return s[len(colon_prefix):].strip()
        if s.upper().startswith(eq_prefix.upper()):
            val = s[len(eq_prefix):].strip()
            if val != '?':
                return val
    return None


def _query(ser: serial.Serial, cmd: str, timeout: float = 3.0) -> list[str]:
    ser.reset_input_buffer()
    ser.write((cmd + '\r\n').encode('ascii'))
    ser.flush()
    deadline = time.monotonic() + timeout
    out: list[str] = []
    # ser.timeout is set to 0.1 s so readline() polls quickly; the outer
    # deadline controls the total wait per command.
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


def read_device_info(
    port: str,
    baud: int = 115200,
    timeout_per_cmd: float = 3.0,
) -> DongleInfo:
    info = DongleInfo(port=port)
    with _serial_lock:
        try:
            ser = serial.Serial(
                port, baud,
                timeout=0.1,    # short per-readline timeout; outer deadline handles total wait
                dsrdtr=False,   # don't assert DTR — FTDI chips use DTR to reset the target
                rtscts=False,   # no hardware flow control
            )
        except serial.SerialException as exc:
            info.errors.append(f'cannot open {port}: {exc}')
            return info
        try:
            time.sleep(1.0)  # let the module settle after port open
            ser.reset_input_buffer()
            # Probe up to 3 times; module may still be booting
            for _ in range(3):
                resp = _query(ser, 'AT', timeout=2.0)
                if any('OK' in line for line in resp):
                    break
                time.sleep(0.3)

            for cmd, key, field_name in _AT_QUERIES:
                lines = _query(ser, cmd, timeout=timeout_per_cmd)
                val = extract(lines, key)
                if val is None:
                    info.errors.append(f'{cmd}: no +{key} response')
                    continue
                if field_name in _INT_FIELDS:
                    try:
                        setattr(info, field_name, int(val))
                    except ValueError:
                        info.errors.append(f'{cmd}: non-int value "{val}"')
                else:
                    setattr(info, field_name, val)
        except serial.SerialException as exc:
            info.errors.append(f'serial error: {exc}')
        finally:
            try:
                ser.close()
            except Exception:
                pass

    # Post-process
    if info.band is not None:
        info.band_name = BAND_NAMES.get(info.band)
    if info.joined_raw is not None:
        info.joined = info.joined_raw.strip() == '1'
    info.joined_raw = None
    return info


def render_yaml(info: DongleInfo, serial_port_override: Optional[str] = None) -> str:
    """Render a ready-to-save transponder.yaml using values read from the dongle.

    Missing fields fall back to the same placeholders as transponder.yaml.example.
    """
    port = serial_port_override or info.port
    band = info.band_name or 'KR920'
    dr = info.datarate if info.datarate is not None else 3
    dev_eui = info.dev_eui or '0000000000000000'
    join_eui = info.join_eui or '0000000000000000'
    app_key = info.app_key or '00000000000000000000000000000000'

    return textwrap.dedent(f"""\
        # Generated from dongle {info.port} ({info.firmware or 'unknown firmware'}).
        # Review and fill the ChirpStack-side values (join_eui, app_key) if the
        # dongle returned placeholders above.
        lora_transponder_bridge:
          ros__parameters:
            serial_port: {port}
            baud: 115200

            dev_eui: "{dev_eui}"
            join_eui: "{join_eui}"
            app_key: "{app_key}"

            band: {band}
            tx_datarate: {dr}
            tx_interval_s: 60.0
            fport: 2
            confirmed: false

            pose_topic: /amcl_pose
            odom_topic: /odom
            gps_topic: /fix
            battery_topic: /battery_state
            use_gps: false

            mode: 0
        """)


def write_param(port: str, cmd: str, baud: int = 115200) -> tuple[bool, str]:
    """Send any write AT command (e.g. 'AT+BAND=6') and return (ok, message)."""
    with _serial_lock:
        try:
            ser = serial.Serial(port, baud, timeout=0.1, dsrdtr=False, rtscts=False)
        except serial.SerialException as exc:
            return False, f'cannot open {port}: {exc}'
        try:
            time.sleep(0.3)
            ser.reset_input_buffer()
            lines = _query(ser, cmd, timeout=3.0)
            ok = any(line == 'OK' for line in lines)
            return ok, ('OK' if ok else f'error: {lines}')
        except serial.SerialException as exc:
            return False, f'serial error: {exc}'
        finally:
            try:
                ser.close()
            except Exception:
                pass


def set_tx_power(port: str, value: int, baud: int = 115200) -> tuple[bool, str]:
    """Write AT+TXP=<value> and return (success, message)."""
    with _serial_lock:
        try:
            ser = serial.Serial(port, baud, timeout=0.1, dsrdtr=False, rtscts=False)
        except serial.SerialException as exc:
            return False, f'cannot open {port}: {exc}'
        try:
            time.sleep(0.3)
            ser.reset_input_buffer()
            lines = _query(ser, f'AT+TXP={value}', timeout=3.0)
            ok = any(line == 'OK' for line in lines)
            return ok, ('OK' if ok else f'error: {lines}')
        except serial.SerialException as exc:
            return False, f'serial error: {exc}'
        finally:
            try:
                ser.close()
            except Exception:
                pass


def info_to_payload(info: DongleInfo) -> dict:
    """Serialize DongleInfo for the JSON API (drops the scratch field)."""
    return {
        'port': info.port,
        'dev_eui': info.dev_eui,
        'join_eui': info.join_eui,
        'app_key': info.app_key,
        'band': info.band,
        'band_name': info.band_name,
        'datarate': info.datarate,
        'device_class': info.device_class,
        'network_mode': info.network_mode,
        'join_mode': info.join_mode,
        'joined': info.joined,
        'tx_power': info.tx_power,
        'firmware': info.firmware,
        'errors': info.errors,
    }
