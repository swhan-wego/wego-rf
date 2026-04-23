"""Unit tests for the downlink CLI argument → MQTT body construction."""

import argparse
import base64

import pytest

from lora_transponder.downlink_cli import build_command, parse_args


def _ns(**kwargs) -> argparse.Namespace:
    base = dict(
        mqtt_host='localhost', mqtt_port=1883,
        mqtt_username='', mqtt_password='',
        app_id='app-uuid', dev_eui='ABCD1234ABCD1234',
        port=10, confirmed=False, hex=None, text=None,
    )
    base.update(kwargs)
    return argparse.Namespace(**base)


def test_hex_payload():
    body = build_command(_ns(hex='DEADBEEF'))
    assert body['fPort'] == 10
    assert body['confirmed'] is False
    assert body['devEui'] == 'abcd1234abcd1234'
    assert base64.b64decode(body['data']) == b'\xde\xad\xbe\xef'


def test_text_payload():
    body = build_command(_ns(text='ping'))
    assert base64.b64decode(body['data']) == b'ping'


def test_confirmed_flag():
    body = build_command(_ns(hex='AA', confirmed=True))
    assert body['confirmed'] is True


def test_port_out_of_range():
    with pytest.raises(ValueError):
        build_command(_ns(hex='AA', port=0))
    with pytest.raises(ValueError):
        build_command(_ns(hex='AA', port=300))


def test_empty_payload_rejected():
    with pytest.raises(ValueError):
        build_command(_ns(hex=''))


def test_argparse_requires_payload():
    with pytest.raises(SystemExit):
        parse_args(['--app-id', 'x', '--dev-eui', 'AABB'])
