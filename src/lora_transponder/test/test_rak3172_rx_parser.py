"""Unit tests for the +EVT:RX line parser used to ingest downlinks."""

import pytest

from lora_transponder.rak3172_at import parse_rx_event


def test_colon_form_with_window_and_metrics():
    line = '+EVT:RX_1:-95:7.5:UNICAST:10:DEADBEEF'
    rx = parse_rx_event(line)
    assert rx is not None
    assert rx.fport == 10
    assert rx.payload == bytes.fromhex('DEADBEEF')
    assert rx.rssi == -95
    assert rx.snr == 7.5
    assert rx.rx_window == 1


def test_comma_form_window_2():
    line = '+EVT:RX_2,-92,5,UNICAST,10,01020304'
    rx = parse_rx_event(line)
    assert rx is not None
    assert rx.rx_window == 2
    assert rx.rssi == -92
    assert rx.snr == 5.0
    assert rx.payload == b'\x01\x02\x03\x04'


def test_terse_form_no_window():
    line = '+EVT:RX,10,-90,8,AA'
    rx = parse_rx_event(line)
    assert rx is not None
    assert rx.fport == 10
    assert rx.payload == b'\xaa'


def test_non_rx_line_returns_none():
    assert parse_rx_event('+EVT:TX_DONE') is None
    assert parse_rx_event('OK') is None
    assert parse_rx_event('') is None


def test_malformed_hex_returns_none():
    # Odd-length hex would raise; parser must guard.
    assert parse_rx_event('+EVT:RX_1:-95:7:UNICAST:10:ABC') is None
