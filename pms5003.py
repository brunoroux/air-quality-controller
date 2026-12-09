"""PMS5003 Particulate Matter Sensor Driver"""

import time

FRAME_LENGTH = 32
START_BYTE_1 = 0x42
START_BYTE_2 = 0x4D


class PMS5003:
    def __init__(self, uart):
        self.uart = uart

    def read(self, timeout_ms=3000):
        """Returns (pm1_0, pm2_5, pm10) in µg/m³ (standard atmosphere)"""
        # Clear buffer
        while self.uart.any():
            self.uart.read(1)

        # Wait for data
        start = time.ticks_ms()
        while self.uart.any() < FRAME_LENGTH:
            if time.ticks_diff(time.ticks_ms(), start) > timeout_ms:
                raise OSError("Timeout waiting for PMS5003 data")
            time.sleep_ms(10)

        # Find frame start
        frame = None
        for _ in range(64):
            b = self.uart.read(1)
            if b and b[0] == START_BYTE_1:
                b2 = self.uart.read(1)
                if b2 and b2[0] == START_BYTE_2:
                    # Found start, read rest of frame
                    rest = self.uart.read(FRAME_LENGTH - 2)
                    if rest and len(rest) == FRAME_LENGTH - 2:
                        frame = bytes([START_BYTE_1, START_BYTE_2]) + rest
                        break

        if not frame:
            raise OSError("Could not find PMS5003 frame")

        # Verify checksum
        checksum = (frame[30] << 8) | frame[31]
        calculated = sum(frame[:30])
        if checksum != calculated:
            raise ValueError("PMS5003 checksum mismatch")

        # Extract values (standard atmosphere)
        pm1_0 = (frame[4] << 8) | frame[5]
        pm2_5 = (frame[6] << 8) | frame[7]
        pm10 = (frame[8] << 8) | frame[9]

        return pm1_0, pm2_5, pm10
