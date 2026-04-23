"""14-byte big-endian binary payload for robot LoRaWAN uplink (port 2)."""

from dataclasses import dataclass
import struct


PAYLOAD_FORMAT = '>iihhBB'  # lat, lon, yaw, alt_cm, battery_pct, status
PAYLOAD_SIZE = 14

STATUS_MOVING = 1 << 0
STATUS_CHARGING = 1 << 1
STATUS_ERROR = 1 << 2
STATUS_MODE_SHIFT = 4
STATUS_MODE_MASK = 0xF0


@dataclass
class TransponderPayload:
    lat_deg: float
    lon_deg: float
    yaw_deg: float
    alt_m: float
    battery_pct: int
    status: int

    @property
    def moving(self) -> bool:
        return bool(self.status & STATUS_MOVING)

    @property
    def charging(self) -> bool:
        return bool(self.status & STATUS_CHARGING)

    @property
    def error(self) -> bool:
        return bool(self.status & STATUS_ERROR)

    @property
    def mode(self) -> int:
        return (self.status & STATUS_MODE_MASK) >> STATUS_MODE_SHIFT


def _clamp(value: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, value))


def encode(
    lat_deg: float,
    lon_deg: float,
    yaw_deg: float,
    alt_m: float,
    battery_pct: int,
    status: int,
) -> bytes:
    lat = _clamp(round(lat_deg * 1e7), -90_0000000, 90_0000000)
    lon = _clamp(round(lon_deg * 1e7), -180_0000000, 180_0000000)
    yaw = _clamp(round(yaw_deg * 100), -18000, 18000)
    alt = _clamp(round(alt_m * 100), -32768, 32767)
    batt = _clamp(int(battery_pct), 0, 100)
    stat = int(status) & 0xFF
    return struct.pack(PAYLOAD_FORMAT, lat, lon, yaw, alt, batt, stat)


def decode(buf: bytes) -> TransponderPayload:
    if len(buf) != PAYLOAD_SIZE:
        raise ValueError(f'expected {PAYLOAD_SIZE} bytes, got {len(buf)}')
    lat, lon, yaw, alt, batt, stat = struct.unpack(PAYLOAD_FORMAT, buf)
    return TransponderPayload(
        lat_deg=lat / 1e7,
        lon_deg=lon / 1e7,
        yaw_deg=yaw / 100.0,
        alt_m=alt / 100.0,
        battery_pct=batt,
        status=stat,
    )


def to_hex(buf: bytes) -> str:
    return buf.hex().upper()


def from_hex(text: str) -> bytes:
    return bytes.fromhex(text)
