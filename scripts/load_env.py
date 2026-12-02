Import("env")
import os

ROOT_ENV = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", ".env"))
STR_KEYS = (
    "WIFI_SSID",
    "WIFI_PASSWORD",
    "OTA_PASSWORD",
    "MQTT_USER",
    "MQTT_PASSWORD",
    "MQTT_BROKER_1",
    "MQTT_BROKER_2",
    "MQTT_BROKER_3",
    "NTP_SERVER_3",
)
INT_KEYS = ("OTA_PORT", "MQTT_PORT")

if os.path.isfile(ROOT_ENV):
    with open(ROOT_ENV, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            k = k.strip()
            v = v.strip().strip('"').strip("'")
            os.environ.setdefault(k, v)

def get_req(key):
    val = os.environ.get(key)
    if val is None or val == "":
        raise RuntimeError(f"Missing required setting '{key}' in {ROOT_ENV} or environment")
    return val

defines = []
for k in STR_KEYS:
    escaped = get_req(k).replace("\\", "\\\\").replace('"', '\\"')
    defines.append((k, f'\\"{escaped}\\"'))

for k in INT_KEYS:
    defines.append((k, f"{int(get_req(k))}U"))

proj_name = os.path.basename(os.path.abspath(env["PROJECT_DIR"]))
host_key = "PUMP_HOSTNAME" if proj_name == "node_pump_controller" else "ESP8266_HOSTNAME"
host_escaped = get_req(host_key).replace("\\", "\\\\").replace('"', '\\"')
defines.append(("DEVICE_HOSTNAME", f'\\"{host_escaped}\\"'))

env.Append(CPPDEFINES=defines)
