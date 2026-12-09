"""SHT31 Temperature/Humidity Sensor Driver"""

import time

SHT31_ADDR = 0x44
CMD_MEASURE = b'\x24\x00'  # High repeatability measurement


class SHT31:
    def __init__(self, i2c, addr=SHT31_ADDR):
        self.i2c = i2c
        self.addr = addr

    def read(self):
        """Returns (temperature_celsius, humidity_percent)"""
        # Send measurement command
        self.i2c.writeto(self.addr, CMD_MEASURE)
        time.sleep_ms(20)

        # Read 6 bytes: temp(2) + crc(1) + humidity(2) + crc(1)
        data = self.i2c.readfrom(self.addr, 6)

        # Verify CRCs
        if not self._check_crc(data[0:2], data[2]):
            raise ValueError("Temperature CRC mismatch")
        if not self._check_crc(data[3:5], data[5]):
            raise ValueError("Humidity CRC mismatch")

        # Convert raw values
        raw_temp = (data[0] << 8) | data[1]
        raw_humidity = (data[3] << 8) | data[4]

        temp = -45.0 + 175.0 * raw_temp / 65535.0
        humidity = 100.0 * raw_humidity / 65535.0

        return temp, humidity

    def _check_crc(self, data, crc):
        calculated = 0xFF
        for byte in data:
            calculated ^= byte
            for _ in range(8):
                if calculated & 0x80:
                    calculated = ((calculated << 1) ^ 0x31) & 0xFF
                else:
                    calculated = (calculated << 1) & 0xFF
        return calculated == crc
