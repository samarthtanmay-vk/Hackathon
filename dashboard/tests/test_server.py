"""Software tests for the dashboard server and simulator (no hardware).

    python -m unittest discover -s dashboard/tests -v
"""
import json
import pathlib
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import server  # noqa: E402


class SimFlow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.hub = server.Hub(pathlib.Path(cls.tmp.name), server.Notifier("https://example.invalid", None))
        cls.hub.source = "sim"
        cls.sim = server.SimSource(cls.hub)
        cls.httpd = server.ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(cls.hub, cls.sim, None, True))
        cls.port = cls.httpd.server_address[1]
        threading.Thread(target=cls.httpd.serve_forever, daemon=True).start()
        cls.wait_state("IDLE")

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.tmp.cleanup()

    @classmethod
    def wait_state(cls, s, timeout=15):
        t = time.time()
        while time.time() - t < timeout:
            if cls.sim.state == s:
                return
            time.sleep(0.05)
        raise AssertionError(f"timeout waiting for {s}, state is {cls.sim.state}")

    def post(self, cmd, **kw):
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}/api/cmd", data=json.dumps({"cmd": cmd, **kw}).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_1_unknown_commands_rejected(self):
        self.assertEqual(self.post("start")[0], 400)
        self.assertEqual(self.post("rm -rf")[0], 400)
        self.assertEqual(self.post("label", label="GREAT")[0], 400)

    def test_2_full_workflow(self):
        self.post("restart")
        time.sleep(0.3)
        self.assertEqual(self.sim.state, "IDLE", "dashboard alone must never start the motor")
        self.post("sim_button_short")
        self.wait_state("RUNNING")
        time.sleep(2.0)
        self.post("sim_fault")
        self.wait_state("AWAIT_ARM_UP")
        self.post("arm_up")
        self.wait_state("AWAIT_REPLACEMENT")
        self.post("sim_button_short")
        self.assertEqual(self.sim.state, "AWAIT_REPLACEMENT")
        self.post("replaced")
        self.wait_state("AWAIT_ARM_DOWN")
        self.post("arm_down")
        self.wait_state("READY_TO_RESTART")
        self.post("restart")
        time.sleep(0.3)
        self.assertEqual(self.sim.state, "READY_TO_RESTART")
        self.post("sim_button_short")
        self.wait_state("RUNNING")
        self.post("stop")
        self.wait_state("IDLE")

    def test_3_snapshot_and_logs(self):
        with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/api/snapshot", timeout=5) as r:
            snap = json.loads(r.read())
        self.assertEqual(snap["source"], "sim")
        self.assertIn("state", snap["tel"])
        self.assertTrue(list(pathlib.Path(self.tmp.name).glob("features_*.csv")))


if __name__ == "__main__":
    unittest.main()
