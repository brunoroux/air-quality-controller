"""WiFi connection management"""

import network
import time
import config
import log


def connect():
    """Connect to WiFi, returns True if successful"""
    if not config.WIFI_SSID:
        log.debug("WiFi not configured")
        return False

    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    time.sleep(1)  # ESP32-C6 needs delay after activation

    if wlan.isconnected():
        log.debug("Already connected to WiFi")
        return True

    log.info(f"Connecting to {config.WIFI_SSID}...")
    wlan.connect(config.WIFI_SSID, config.WIFI_PASSWORD)

    # Wait for connection
    for _ in range(20):
        if wlan.isconnected():
            ip = wlan.ifconfig()[0]
            log.info(f"Connected, IP: {ip}")
            return True
        time.sleep(0.5)

    status = wlan.status()
    # ESP32-C6 may return different codes than standard ESP32
    log.error(f"WiFi failed, status={status}")
    try:
        log.error(f"ifconfig: {wlan.ifconfig()}")
    except:
        pass
    return False


def is_connected():
    """Check if WiFi is connected"""
    wlan = network.WLAN(network.STA_IF)
    return wlan.isconnected()
