"""Air Quality Controller - Main entry point"""

from machine import Pin, I2C, UART
import time
import config
import log
import wifi
import influx
from sht31 import SHT31
from pms5003 import PMS5003


def setup_hardware():
    """Initialize all hardware peripherals"""
    log.debug("Initializing I2C...")
    i2c = I2C(0, sda=Pin(config.I2C_SDA), scl=Pin(config.I2C_SCL), freq=100000)

    log.debug("Initializing UART...")
    uart = UART(1, baudrate=9600, tx=Pin(config.PMS_TX), rx=Pin(config.PMS_RX))

    log.debug("Initializing relay...")
    relay = Pin(config.RELAY_PIN, Pin.OUT)
    relay.value(1)  # Start with fan off (active-low relay)

    return i2c, uart, relay


def read_temperature_humidity(sht):
    """Read from SHT31 sensor, returns (temp, humidity) or (None, None) on error"""
    try:
        temp, humidity = sht.read()
        log.debug(f"SHT31 raw: temp={temp}, humidity={humidity}")
        return temp, humidity
    except Exception as e:
        log.error(f"SHT31: {e}")
        return None, None


def read_air_quality(pms):
    """Read from PMS5003 sensor, returns (pm1, pm25, pm10) or (None, None, None) on error"""
    try:
        pm1, pm25, pm10 = pms.read()
        log.debug(f"PMS5003 raw: pm1={pm1}, pm25={pm25}, pm10={pm10}")
        return pm1, pm25, pm10
    except Exception as e:
        log.error(f"PMS5003: {e}")
        return None, None, None


def check_thresholds(temp, humidity, pm25):
    """Check if any threshold is exceeded, returns True if fan should run"""
    if pm25 is not None and pm25 > config.PM25_THRESHOLD:
        log.debug(f"PM2.5 ({pm25}) exceeds threshold ({config.PM25_THRESHOLD})")
        return True
    if temp is not None and temp > config.TEMP_THRESHOLD:
        log.debug(f"Temp ({temp}) exceeds threshold ({config.TEMP_THRESHOLD})")
        return True
    if humidity is not None and humidity > config.HUMIDITY_THRESHOLD:
        log.debug(f"Humidity ({humidity}) exceeds threshold ({config.HUMIDITY_THRESHOLD})")
        return True
    return False


def print_readings(temp, humidity, pm1, pm25, pm10):
    """Print sensor readings"""
    if temp is not None:
        log.info(f"Temp: {temp:.1f}C  Humidity: {humidity:.1f}%")
    if pm25 is not None:
        log.info(f"PM1.0: {pm1}  PM2.5: {pm25}  PM10: {pm10} µg/m³")


def main():
    # Brief delay to allow mpremote to connect before loop starts
    log.debug("Starting in 2 seconds...")
    time.sleep(2)

    # Connect to WiFi if configured
    wifi.connect()

    i2c, uart, relay = setup_hardware()

    sht = SHT31(i2c)
    pms = PMS5003(uart)

    log.info("Air Quality Controller Started")
    log.debug(f"Read interval: {config.READ_INTERVAL}s")

    while True:
        temp, humidity = read_temperature_humidity(sht)
        pm1, pm25, pm10 = read_air_quality(pms)

        print_readings(temp, humidity, pm1, pm25, pm10)

        # Send to InfluxDB (reconnect WiFi if needed)
        if not wifi.is_connected():
            wifi.connect()
        if wifi.is_connected():
            influx.send_metrics(temp, humidity, pm1, pm25, pm10)

        fan_on = check_thresholds(temp, humidity, pm25)
        relay.value(0 if fan_on else 1)  # Active-low relay
        log.info(f"Fan: {'ON' if fan_on else 'OFF'}")

        log.info("---")
        time.sleep(config.READ_INTERVAL)


if __name__ == "__main__":
    main()
