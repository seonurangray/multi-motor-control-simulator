import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from test_simulator import BINARY
from web.server import make_server


class WebTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = make_server(0, BINARY)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.url = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.thread.join()
        cls.server.server_close()

    def send(self, payload, headers=None):
        request = Request(self.url + "/api/run", json.dumps(payload).encode(),
                          {"Content-Type": "application/json", **(headers or {})})
        with urlopen(request, timeout=5) as response:
            return json.load(response)

    def test_http_contract_supports_each_motor(self):
        for motor, target in (("dc", 600), ("stepper", 90), ("bldc", -600)):
            with self.subTest(motor=motor):
                result = self.send({"motor": motor, "target": target, "transport": "rs485"})
                self.assertEqual(result["config"]["motor"], motor)
                self.assertEqual(result["events"][1]["detail"], "target_accepted")
                self.assertEqual(result["samples"][25]["target"], target)

    def test_invalid_json_shapes_and_cross_origin_requests(self):
        for payload in ([], {"target": True}, {"target": 0, "ignored": 1},
                        {"target": float("nan")}, {"target": 4000}, {"reset": "true"}):
            with self.subTest(payload=payload), self.assertRaises(HTTPError) as caught:
                self.send(payload)
            self.assertEqual(caught.exception.code, 400)

        with self.assertRaises(HTTPError) as caught:
            self.send({"target": 10}, {"Origin": "https://example.com"})
        self.assertEqual(caught.exception.code, 403)

    def test_only_screen_assets_are_served(self):
        with urlopen(self.url + "/", timeout=5) as response:
            self.assertEqual(response.status, 200)
            self.assertIn("모터 제어", response.read().decode())

        for path in ("/DESIGN.md", "/.git/config"):
            with self.subTest(path=path), self.assertRaises(HTTPError) as caught:
                urlopen(self.url + path, timeout=5)
            self.assertEqual(caught.exception.code, 404)
