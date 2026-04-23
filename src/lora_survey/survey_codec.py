"""Survey payload codec for LoRaWAN RF field survey.

Uplink  (robot → gateway): 14 bytes, fPort=3
  lat(i32×1e7) | lon(i32×1e7) | timestamp(u32 Unix sec) | index(u16)

Downlink (gateway → robot): 2 bytes, fPort=3
  index(u16)
"""

from __future__ import annotations
import struct

FPORT     = 3
UL_FMT    = '>iiIH'   # int32, int32, uint32, uint16 = 14 bytes
DL_FMT    = '>H'      # uint16 = 2 bytes
UL_SIZE   = struct.calcsize(UL_FMT)   # 14
DL_SIZE   = struct.calcsize(DL_FMT)   # 2


def encode_uplink(lat: float, lon: float, timestamp_s: float, index: int) -> bytes:
    return struct.pack(
        UL_FMT,
        round(lat * 1e7),
        round(lon * 1e7),
        int(timestamp_s) & 0xFFFFFFFF,
        int(index) & 0xFFFF,
    )


def decode_uplink(buf: bytes) -> dict:
    if len(buf) < UL_SIZE:
        raise ValueError(f'uplink needs {UL_SIZE} bytes, got {len(buf)}')
    lat_i, lon_i, ts, idx = struct.unpack(UL_FMT, buf[:UL_SIZE])
    return {
        'lat':       lat_i / 1e7,
        'lon':       lon_i / 1e7,
        'timestamp': ts,
        'index':     idx,
    }


def encode_downlink(index: int) -> bytes:
    return struct.pack(DL_FMT, int(index) & 0xFFFF)


def decode_downlink(buf: bytes) -> dict:
    if len(buf) < DL_SIZE:
        raise ValueError(f'downlink needs {DL_SIZE} bytes, got {len(buf)}')
    idx, = struct.unpack(DL_FMT, buf[:DL_SIZE])
    return {'index': idx}
