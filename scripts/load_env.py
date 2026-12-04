import os
import re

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
MAC_RE = re.compile(r"^([0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}$")


def strip_env_value(raw_val):
    s = raw_val.strip()
    if len(s) >= 2 and s[0] in ('"', "'"):
        q = s[0]
        end = s.find(q, 1)
        if end >= 0:
            tail = s[end + 1:].strip()
            if not tail or tail.startswith("#"):
                return s[1:end]
    hash_pos = s.find(" #")
    if hash_pos >= 0:
        s = s[:hash_pos].rstrip()
    return s


def load_dotenv_map(env_path):
    vals = {}
    if not os.path.isfile(env_path):
        return vals
    with open(env_path, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            vals[k.strip()] = strip_env_value(v)
    return vals


def resolve_setting(key, dotenv_vals, env_map=os.environ, warn_fn=print):
    file_val = dotenv_vals.get(key)
    amb_val = env_map.get(key)
    if amb_val is not None and amb_val != "":
        if file_val is not None and amb_val != file_val:
            warn_fn(f"[load_env] Note: environment variable '{key}' overrides .env")
        return amb_val
    return file_val


def escape_c_str_for_scons(val):
    return (
        val.replace("\\", "\\\\")
        .replace('"', '\\"')
        .replace("$", "$$")
    )


def _is_valid_unicast_mac(octets):
    return any(octets) and not all(b == 0xFF for b in octets) and not (octets[0] & 0x01)


def parse_opt_mac(key, dotenv_vals, env_map=os.environ):
    val = resolve_setting(key, dotenv_vals, env_map)
    if not val or not val.strip():
        return None
    s = val.strip()
    if not MAC_RE.match(s):
        raise RuntimeError(f"Invalid MAC format for '{key}': '{s}'")
    octets = [int(p, 16) for p in re.split(r"[:-]", s)]
    if not _is_valid_unicast_mac(octets):
        raise RuntimeError(f"Invalid non-unicast MAC for '{key}': '{s}'")
    return "{" + ",".join(f"0x{b:02X}" for b in octets) + "}"


def build_cppdefines(proj_dir, dotenv_vals, env_map=os.environ):
    def req(key):
        val = resolve_setting(key, dotenv_vals, env_map)
        if val is None or val == "":
            raise RuntimeError(f"Missing required setting '{key}' in .env or environment")
        return val

    defines = []
    for k in STR_KEYS:
        defines.append((k, f'\\"{escape_c_str_for_scons(req(k))}\\"'))
    for k in INT_KEYS:
        v = int(req(k))
        if v < 1 or v > 65535:
            raise RuntimeError(f"Invalid port value for '{k}': {v}")
        defines.append((k, f"{v}U"))

    proj_name = os.path.basename(os.path.abspath(proj_dir))
    is_pump = proj_name == "node_pump_controller"
    host_key = "PUMP_HOSTNAME" if is_pump else "ESP8266_HOSTNAME"
    hostname = req(host_key)
    defines.append(("DEVICE_HOSTNAME", f'\\"{escape_c_str_for_scons(hostname)}\\"'))

    peer_key = "ESPNOW_WATER_MON_MAC" if is_pump else "ESPNOW_PUMP_CTRL_MAC"
    peer_init = parse_opt_mac(peer_key, dotenv_vals, env_map)
    if peer_init:
        defines.append(("ESPNOW_PEER_MAC", peer_init))

    ota_cfg = {
        "host": resolve_setting("OTA_HOST", dotenv_vals, env_map) or f"{hostname}.local",
        "port": str(int(resolve_setting("OTA_PORT", dotenv_vals, env_map) or "8266")),
        "pass": env_map.get("OTA_PASS") or req("OTA_PASSWORD"),
    }
    return defines, ota_cfg


def _apply_to_scons():
    Import("env")
    proj_dir = env["PROJECT_DIR"]
    root_env = os.path.abspath(os.path.join(proj_dir, "..", ".env"))
    dotenv_vals = load_dotenv_map(root_env)
    defines, ota_cfg = build_cppdefines(proj_dir, dotenv_vals)
    env.Append(CPPDEFINES=defines)

    pio_env = env.get("PIOENV", "")
    if pio_env.endswith("_ota"):
        env.Replace(
            UPLOAD_PORT=ota_cfg["host"],
            UPLOAD_FLAGS=[
                f"--port={ota_cfg['port']}",
                "--auth=" + ota_cfg["pass"].replace("$", "$$"),
            ],
        )


if "Import" in globals():
    _apply_to_scons()
