import os
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import load_env  # noqa: E402


def main():
    assert load_env.escape_c_str_for_scons('My$Pass\\"99') == 'My$$Pass\\\\\\"99'
    assert load_env.strip_env_value('"a\'b"') == "a'b"
    assert load_env.strip_env_value('"my#pass" # inline comment') == "my#pass"
    assert load_env.strip_env_value("'quoted_val' # note") == "quoted_val"
    assert load_env.strip_env_value("value_1 # inline comment") == "value_1"

    with tempfile.TemporaryDirectory() as td:
        env_path = os.path.join(td, ".env")
        proj_dir = os.path.join(td, "node_pump_controller")
        os.makedirs(proj_dir)
        with open(env_path, "w", encoding="utf-8") as f:
            f.write(
                'WIFI_SSID="Home$Net"\n'
                "WIFI_PASSWORD='P@$$word\"1'\n"
                "OTA_PASSWORD=Ota$Pass123\n"
                "OTA_PORT=8266\n"
                "MQTT_USER=u1\n"
                "MQTT_PASSWORD=mp$2\n"
                "MQTT_PORT=1883\n"
                "MQTT_BROKER_1=mqtt.lan\n"
                "MQTT_BROKER_2=mqtt.local\n"
                "MQTT_BROKER_3=192.168.1.1\n"
                "NTP_SERVER_3=192.168.1.1\n"
                "ESP8266_HOSTNAME=node_water_monitor\n"
                "PUMP_HOSTNAME=node_pump_controller\n"
                "ESPNOW_WATER_MON_MAC=a4:cf:12:34:56:78\n"
            )
        m = load_env.load_dotenv_map(env_path)
        defines, ota = load_env.build_cppdefines(proj_dir, m, env_map={})
        d = dict(defines)
        assert d["WIFI_SSID"] == '\\"Home$$Net\\"'
        assert d["OTA_PASSWORD"] == '\\"Ota$$Pass123\\"'
        assert d["ESPNOW_PEER_MAC"] == "{0xA4,0xCF,0x12,0x34,0x56,0x78}"
        assert ota["host"] == "node_pump_controller.local"
        assert ota["pass"] == "Ota$Pass123"

        # Stale OTA_PASS in .env must NOT shadow OTA_PASSWORD, while explicit env OTA_PASS DOES
        m_stale = dict(m, OTA_PASS="OldStalePass")
        _, ota_stale = load_env.build_cppdefines(proj_dir, m_stale, env_map={})
        assert ota_stale["pass"] == "Ota$Pass123"
        _, ota_cli = load_env.build_cppdefines(proj_dir, m_stale, env_map={"OTA_PASS": "CliPass"})
        assert ota_cli["pass"] == "CliPass"

        for bad_mac in ("00:00:00:00:00:00", "ff:ff:ff:ff:ff:ff", "01:00:5e:00:00:fb", "bad"):
            try:
                load_env.parse_opt_mac("M", {"M": bad_mac}, env_map={})
                raise AssertionError(f"Expected error for {bad_mac}")
            except RuntimeError:
                pass

        for bad_port in ("0", "-1", "65536"):
            try:
                load_env.build_cppdefines(proj_dir, dict(m, MQTT_PORT=bad_port), env_map={})
                raise AssertionError(f"Expected error for port {bad_port}")
            except RuntimeError:
                pass

    print("ALL LOAD_ENV UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
