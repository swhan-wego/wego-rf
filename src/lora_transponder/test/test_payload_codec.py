import pytest

from lora_transponder import payload_codec
from lora_transponder.payload_codec import (
    STATUS_CHARGING,
    STATUS_MOVING,
    PAYLOAD_SIZE,
)


def test_size_is_14_bytes():
    buf = payload_codec.encode(37.5665, 126.9780, 90.0, 0.0, 100, 0)
    assert len(buf) == PAYLOAD_SIZE


def test_round_trip_seoul():
    buf = payload_codec.encode(
        lat_deg=37.5665000,
        lon_deg=126.9780000,
        yaw_deg=45.67,
        alt_m=12.34,
        battery_pct=87,
        status=STATUS_MOVING | (3 << 4),
    )
    d = payload_codec.decode(buf)
    assert abs(d.lat_deg - 37.5665000) < 1e-6
    assert abs(d.lon_deg - 126.9780000) < 1e-6
    assert abs(d.yaw_deg - 45.67) < 0.01
    assert abs(d.alt_m - 12.34) < 0.01
    assert d.battery_pct == 87
    assert d.moving is True
    assert d.charging is False
    assert d.mode == 3


def test_negative_coords():
    buf = payload_codec.encode(-33.8688, 151.2093, -179.99, -5.5, 0, 0)
    d = payload_codec.decode(buf)
    assert abs(d.lat_deg - -33.8688) < 1e-6
    assert abs(d.lon_deg - 151.2093) < 1e-6
    assert abs(d.yaw_deg - -179.99) < 0.01
    assert abs(d.alt_m - -5.5) < 0.01


def test_clamping():
    buf = payload_codec.encode(0, 0, 0, 0, 200, STATUS_CHARGING)
    d = payload_codec.decode(buf)
    assert d.battery_pct == 100
    assert d.charging is True


def test_decode_rejects_wrong_length():
    with pytest.raises(ValueError):
        payload_codec.decode(b'\x00' * 13)


def test_hex_round_trip():
    buf = payload_codec.encode(37.5, 127.0, 0.0, 0.0, 50, 0)
    assert payload_codec.from_hex(payload_codec.to_hex(buf)) == buf
