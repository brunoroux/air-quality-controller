"""Manual fan control for testing"""

from machine import Pin
import config

_relay = None

def _get_relay():
    global _relay
    if _relay is None:
        _relay = Pin(config.RELAY_PIN, Pin.OUT)
    return _relay

def on():
    _get_relay().value(0)  # Active-low relay
    print("Fan ON")

def off():
    _get_relay().value(1)  # Active-low relay
    print("Fan OFF")

def toggle():
    r = _get_relay()
    r.value(1 - r.value())
    print("Fan", "OFF" if r.value() else "ON")  # Active-low
