"""Exercise real HTTP adapters using simulated feedback only."""

import ipaddress
import json
import unittest
from unittest.mock import Mock, patch

from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from src.api import desktop, wheeled
from src.robots.desktop import console
from src.core.feedback import StreamPool
from src.core.paths import ROOT

LAN = "192.168.7.42"
IFACE = ipaddress.ip_interface(LAN + "/24")


class Routes(unittest.TestCase):
    def setUp(self):
        self.app = desktop.create_app(IFACE)
        self.origin = f"http://{LAN}:8088"
        self.headers = {"origin": self.origin}
        # No context-managed lifespan: never start ROS readers or SDK sessions.
        self.client = TestClient(
            self.app, base_url=self.origin, client=("192.168.7.21", 42001)
        )
        self.addCleanup(self.client.close)
        self.addCleanup(console.release)
        self.addCleanup(console.latest.clear)
        console.latest.clear()
        self.addCleanup(patch.stopall)
        patch.object(console, "allowed", return_value="").start()

    def test_frontends(self):
        wheel = TestClient(wheeled.app)
        for app, path in ((self.client, "/app.js"), (wheel, "/static/app.js")):
            self.assertEqual(app.get("/").status_code, 200)
            self.assertEqual(app.get("/shared/angles.js").status_code, 200)
            self.assertEqual(app.get(path).status_code, 200)
        self.assertEqual(self.client.get("/api/catalog").status_code, 404)
        self.assertEqual(wheel.get("/state").status_code, 404)
        self.assertEqual(
            self.client.get("/config/local/desktop.local.json").status_code, 404
        )
        wheel.close()

    def test_loopback_and_subnet(self):
        for client, host, status in [
            ("127.0.0.1", "localhost", 200),
            ("127.0.0.1", "127.0.0.1", 200),
            ("::1", "[::1]", 200),
            ("192.168.7.16", "localhost", 403),
            ("192.168.8.4", LAN, 403),
            ("192.168.7.30", "other", 403),
        ]:
            http = TestClient(
                self.app, client=(client, 46201), base_url=f"http://{host}:8088"
            )
            self.assertEqual(http.get("/state").status_code, status)
            http.close()

    def test_origin(self):
        for origin in ("http://localhost:8088", "http://other", ""):
            self.assertEqual(
                self.client.post(
                    "/api", headers={"origin": origin}, json={"op": "claim"}
                ).status_code,
                403,
            )
            with self.assertRaises(WebSocketDisconnect):
                with self.client.websocket_connect(
                    f"ws://{LAN}:8088/control", headers={"origin": origin}
                ):
                    pass
        self.assertIsNone(console.lease)

    def test_exclusive_and_release_on_disconnect(self):
        with self.client.websocket_connect(f"ws://{LAN}:8088/control", headers=self.headers) as first:
            first.send_text("claim")
            token = first.receive_json()["token"]
            self.assertTrue(
                self.client.get("/state", headers={"x-session": token}).json()["mine"]
            )
            with self.client.websocket_connect(
                f"ws://{LAN}:8088/control", headers=self.headers
            ) as other:
                other.send_text("claim")
                self.assertIn("error", other.receive_json())
            self.assertEqual(console.lease, token)
        self.assertIsNone(console.lease)

    def test_no_http_claim_or_bad_token_move(self):
        for op in ("claim", "move"):
            self.assertEqual(
                self.client.post(
                    "/api", headers=self.headers, json={"op": op}
                ).status_code,
                409,
            )
        self.assertIsNone(console.lease)

    def test_prewarm_cannot_acquire(self):
        dummy = Mock()
        dummy.poll.return_value = None
        dummy.stdout.readline.return_value = b"PRIMED\n"
        with (
            patch.object(console, "cfg", {"motion_enabled": True}),
            patch.object(console, "viewed", console.clock()),
            patch.object(console, "last_prep", -100),
            patch.object(console, "warm", None),
            patch.object(console, "prepared", False),
            patch.object(console, "launch", return_value=dummy),
            patch.object(
                console.select, "select", return_value=([dummy.stdout], [], [])
            ),
        ):
            console.manage_standby()
            self.assertTrue(console.prepared)
            dummy.stdin.write.assert_not_called()
            self.assertIsNone(console.lease)

    def test_pool_isolation(self):
        a, b = StreamPool(lambda: Mock(references=0)), StreamPool(lambda: Mock(references=0))
        x, y = a.acquire(), b.acquire()
        self.assertIsNot(x, y)
        self.assertIs(a.acquire(), x)
        self.assertEqual(
            json.loads((ROOT / "config/desktop.json").read_text())["motion_enabled"],
            False,
        )
