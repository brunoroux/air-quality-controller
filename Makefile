# Air Quality Controller - MicroPython
# Adjust PORT to match your device

PORT ?= /dev/tty.usbmodem14101
CHIP ?= esp32c6
FIRMWARE ?= ESP32_GENERIC_C6-20251209-v1.27.0.bin

# All source files to upload
SRC = boot.py config.py secrets.py log.py sht31.py pms5003.py wifi.py influx.py fan.py

.PHONY: upload serial reset ls clean erase flash

# Upload all source files
upload:
	mpremote connect $(PORT) cp $(SRC) :

# Upload a single file: make upload-file F=boot.py
upload-file:
	mpremote connect $(PORT) cp $(F) :

# Connect to serial monitor (Ctrl+A then K to exit)
serial:
	screen $(PORT) 115200

# Soft reset the device
reset:
	mpremote connect $(PORT) reset

# List files on device
ls:
	mpremote connect $(PORT) ls

# Remove all .py files from device
clean:
	mpremote connect $(PORT) rm $(SRC) 2>/dev/null || true

# Upload and reset in one step
deploy: upload reset

# Install mpremote if not present
install-tools:
	pip install mpremote esptool

# Erase flash (wipes everything including filesystem)
erase:
	esptool --chip $(CHIP) --port $(PORT) erase_flash

# Flash MicroPython firmware
flash:
	esptool --chip $(CHIP) --port $(PORT) write_flash -z 0x0 $(FIRMWARE)

# Full reflash: erase + flash firmware + upload code
reflash: erase flash upload
