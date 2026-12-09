"""InfluxDB client for sending metrics"""

import urequests
import config
import log


def send_metrics(temp, humidity, pm1, pm25, pm10):
    """Send sensor readings to InfluxDB"""
    if not config.INFLUX_URL:
        return False

    # Build line protocol: measurement,tag=value field1=value,field2=value
    fields = []
    if temp is not None:
        fields.append(f"temperature={temp}")
    if humidity is not None:
        fields.append(f"humidity={humidity}")
    if pm1 is not None:
        fields.append(f"pm1={pm1}i")
    if pm25 is not None:
        fields.append(f"pm25={pm25}i")
    if pm10 is not None:
        fields.append(f"pm10={pm10}i")

    if not fields:
        return False

    data = f"airquality,location={config.LOCATION} " + ",".join(fields)
    url = f"{config.INFLUX_URL}/api/v2/write?org={config.INFLUX_ORG}&bucket={config.INFLUX_BUCKET}&precision=s"
    headers = {
        "Authorization": f"Token {config.INFLUX_TOKEN}",
        "Content-Type": "text/plain"
    }

    try:
        response = urequests.post(url, data=data, headers=headers)
        ok = response.status_code == 204
        if not ok:
            log.error(f"InfluxDB: {response.status_code}")
        response.close()
        return ok
    except Exception as e:
        log.error(f"InfluxDB: {e}")
        return False
