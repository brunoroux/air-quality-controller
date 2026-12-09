"""Configuration settings - edit this file to customize behavior"""

import secrets

# Logging: "debug" shows everything, "info" shows readings, "error" shows only errors
LOG_LEVEL = "info"

# How often to read sensors (seconds)
READ_INTERVAL = 5

# --- Pin assignments (adjust for your wiring) ---
I2C_SDA = 20
I2C_SCL = 19
PMS_RX = 6
PMS_TX = 7
RELAY_PIN = 0

# --- Thresholds (fan turns on if ANY threshold is exceeded) ---
PM25_THRESHOLD = 35      # µg/m³ (EPA "Unhealthy for Sensitive Groups" = 35.5)
TEMP_THRESHOLD = 30      # Celsius
HUMIDITY_THRESHOLD = 70  # Percent

# --- WiFi & InfluxDB (from secrets.py) ---
WIFI_SSID = secrets.WIFI_SSID
WIFI_PASSWORD = secrets.WIFI_PASSWORD
INFLUX_URL = secrets.INFLUX_URL
INFLUX_TOKEN = secrets.INFLUX_TOKEN

# --- InfluxDB settings (non-secret) ---
INFLUX_ORG = "home"
INFLUX_BUCKET = "airquality"
LOCATION = "shop"
