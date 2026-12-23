import math
import sys
import unittest
from pathlib import Path

from starlette.testclient import TestClient

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Dashboard"))

from server import SerialBridge, app  # noqa: E402
from telemetry import (  # noqa: E402
    KinematicsTracker,
    ParserState,
    format_command,
    parse_telemetry_line,
)


class TelemetryParserTests(unittest.TestCase):
    def test_parses_full_v2_line_with_gf_and_remote_state(self):
        line = "S:00011000 FVM p3.5 e-1.0 L72 R90 | EA42 EB45 CL120 CR135 Gz55.4 Gf41.2 Az-28.1 RAA80\r\n"
        parsed = parse_telemetry_line(line)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["type"], "telemetry")
        self.assertEqual(parsed["sensors"], [0, 0, 0, 1, 1, 0, 0, 0])
        self.assertEqual(parsed["junction"], "F")
        self.assertTrue(parsed["line_valid"])
        self.assertEqual(parsed["mode"], "M")
        self.assertEqual(parsed["mode_name"], "Smooth")
        self.assertAlmostEqual(parsed["p"], 3.5)
        self.assertAlmostEqual(parsed["e"], -1.0)
        self.assertAlmostEqual(parsed["L"], 72.0)
        self.assertAlmostEqual(parsed["R"], 90.0)
        self.assertAlmostEqual(parsed["EA"], 42.0)
        self.assertAlmostEqual(parsed["EB"], 45.0)
        self.assertEqual(parsed["CL"], 120)
        self.assertEqual(parsed["CR"], 135)
        self.assertAlmostEqual(parsed["Gz"], 55.4)
        self.assertAlmostEqual(parsed["Gf"], 41.2)
        self.assertAlmostEqual(parsed["Az"], -28.1)
        self.assertEqual(parsed["drive_mode"], "A")
        self.assertEqual(parsed["profile_override"], "A")
        self.assertEqual(parsed["speed_cap"], 80)

    def test_parses_negative_pwm_and_legacy_lines_with_inferred_mode(self):
        state = ParserState()
        # Curve entry at |e|=2.0 should infer Smooth mode even on 2-letter FV logs.
        line = "S:11111000 LV p2.0 e0.0 L-80 R85 | EA56 EB45 CL110 CR97 Gz90.4 Az466.4"
        parsed = parse_telemetry_line(line, state=state)
        self.assertEqual(parsed["junction"], "L")
        self.assertEqual(parsed["L"], -80.0)
        self.assertEqual(parsed["R"], 85.0)
        self.assertEqual(parsed["drive_mode"], "A")
        self.assertEqual(parsed["mode"], "N")

        line2 = "S:00000110 FV p5.5 e2.0 L91 R51 | EA28 EB30 CL60 CR46 Gz-79.9 Az-158.1"
        parsed2 = parse_telemetry_line(line2, state=state)
        self.assertEqual(parsed2["mode"], "M")
        self.assertNotAlmostEqual(parsed2["Gf"], 0.0)

    def test_parses_boot_log_lines(self):
        parsed = parse_telemetry_line("MPU6050 ready; gyro Z bias=-1.24 dps\r\n")
        self.assertEqual(parsed["type"], "log")
        self.assertIn("MPU6050 ready", parsed["text"])

    def test_format_commands(self):
        self.assertEqual(format_command({"cmd": "stop"}), "STOP\n")
        self.assertEqual(format_command({"cmd": "auto"}), "AUTO\n")
        self.assertEqual(format_command({"cmd": "calibrate"}), "CAL\n")
        self.assertEqual(
            format_command({"cmd": "joystick", "throttle": 64.6, "steer": -150}),
            "J,65,-100\n",
        )
        self.assertEqual(format_command({"cmd": "profile", "profile": "smooth"}), "P,S\n")
        self.assertEqual(format_command({"cmd": "speed", "pct": 10}), "V,20\n")
        with self.assertRaises(ValueError):
            format_command({"cmd": "bad"})

    def test_kinematics_integrates_rotation_and_translation(self):
        k = KinematicsTracker()
        k.step(cl=0, cr=0, gz_dps=90.0, dt_s=0.5, l_duty=80.0, r_duty=80.0)
        self.assertAlmostEqual(k.heading_deg, 45.0, places=3)
        k.step(cl=20, cr=20, gz_dps=0.0, dt_s=0.5, l_duty=80.0, r_duty=80.0)
        self.assertGreater(k.x, 0.0)
        self.assertGreater(k.y, 0.0)
        self.assertAlmostEqual(math.hypot(k.x, k.y), k.x / math.cos(math.radians(45.0)), places=4)


class DashboardServerTests(unittest.TestCase):
    def test_http_routes_and_websocket_status(self):
        client = TestClient(app)
        resp = client.get("/")
        self.assertEqual(resp.status_code, 200)
        self.assertIn("STM32 Line Follower Cockpit", resp.text)
        self.assertEqual(client.get("/static/styles.css").status_code, 200)
        js_resp = client.get("/static/app.js")
        self.assertEqual(js_resp.status_code, 200)
        self.assertIn("SAMPLE_LOG", js_resp.text)

        health = client.get("/api/health").json()
        self.assertEqual(health["type"], "status")
        self.assertFalse(health["car_connected"])
        self.assertIn("rx_count", health)
        self.assertIn("last_rx_age_s", health)

        ports = client.get("/api/ports").json()
        self.assertIn("ports", ports)

        with client.websocket_connect("/ws") as ws:
            initial = ws.receive_json()
            self.assertEqual(initial["type"], "status")
            ws.send_json({"action": "cmd", "payload": {"cmd": "stop"}})
            err = ws.receive_json()
            self.assertEqual(err["type"], "error")
            self.assertIn("not connected", err["message"])

    def test_serial_bridge_car_connected_freshness_state(self):
        class DummySerial:
            is_open = True

            def close(self):
                pass

        b = SerialBridge()
        self.assertFalse(b.status_payload()["car_connected"])
        b._ser = DummySerial()
        b._port_name = "/tmp/cu.c3-ble"
        self.assertTrue(b.status_payload()["connected"])
        self.assertFalse(b.status_payload()["car_connected"])

        import time

        now = time.monotonic()
        b._rx_count = 3
        b._last_rx_mono = now
        b._rx_timestamps.extend([now - 0.1, now - 0.05, now])
        fresh = b.status_payload()
        self.assertTrue(fresh["car_connected"])
        self.assertEqual(fresh["rx_count"], 3)
        self.assertGreater(fresh["rx_hz"], 10.0)

        b._last_rx_mono = now - 3.0
        stale = b.status_payload()
        self.assertTrue(stale["connected"])
        self.assertFalse(stale["car_connected"])


if __name__ == "__main__":
    unittest.main()
