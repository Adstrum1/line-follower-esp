import asyncio
import json
import shutil
import sys
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from websockets.asyncio.client import connect

import server
from simulator import Simulator


def fetch(url):
    try:
        with urllib.request.urlopen(url, timeout=5) as response:
            return response.status, response.headers.get("Content-Type"), response.read().decode("utf-8")
    except urllib.error.HTTPError as error:
        return error.code, None, ""


class ServerTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.runs_dir = Path(tempfile.mkdtemp())
        self.server = await server.start("127.0.0.1", 0, self.runs_dir)
        self.port = self.server.sockets[0].getsockname()[1]
        self.sockets = []

    async def asyncTearDown(self):
        for ws in self.sockets:
            await ws.close()
        self.server.close()
        await self.server.wait_closed()
        shutil.rmtree(self.runs_dir, ignore_errors=True)

    async def open(self, path):
        ws = await connect("ws://127.0.0.1:%d%s" % (self.port, path))
        self.sockets.append(ws)
        return ws

    async def read(self, ws, timeout=3):
        text = await asyncio.wait_for(ws.recv(), timeout)
        return json.loads(text)

    async def read_until(self, ws, kind, timeout=5):
        seen = []
        while True:
            message = await self.read(ws, timeout)
            seen.append(message)
            if message.get("t") == kind:
                return message, seen

    async def read_snapshot(self, ws):
        messages = []
        while True:
            message = await self.read(ws)
            messages.append(message)
            if message["t"] == "runs":
                return messages

    async def open_ui(self):
        ui = await self.open("/ui")
        await self.read_snapshot(ui)
        return ui

    async def open_robot(self, ui=None):
        robot = await self.open("/robot")
        if ui is not None:
            message, _ = await self.read_until(ui, "link")
            self.assertEqual(message["robot"], 1)
        return robot

    async def send(self, ws, data):
        await ws.send(json.dumps(data))

    async def no_message(self, ws, wait=0.3):
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wait_for(ws.recv(), wait)

    async def test_http_pages(self):
        base = "http://127.0.0.1:%d" % self.port
        status, content_type, body = await asyncio.to_thread(fetch, base + "/")
        self.assertEqual(status, 200)
        self.assertIn("text/html", content_type)
        self.assertIn("<html", body)
        status, content_type, _ = await asyncio.to_thread(fetch, base + "/app.js")
        self.assertEqual(status, 200)
        self.assertIn("javascript", content_type)
        status, content_type, _ = await asyncio.to_thread(fetch, base + "/style.css")
        self.assertEqual(status, 200)
        self.assertIn("text/css", content_type)
        status, _, _ = await asyncio.to_thread(fetch, base + "/nothing")
        self.assertEqual(status, 404)

    async def test_robot_messages_relayed_to_ui(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        sent = [
            '{"t":"hb","rssi":-61}',
            '{"t":"state","state":"FollowLine","fault":"None"}',
            '{"t":"frame","mask":4,"pos":-250,"lost":0}',
            '{"t":"msg","text":"calibration ok"}',
        ]
        for text in sent:
            await robot.send(text)
        for text in sent:
            self.assertEqual(await self.read(ui), json.loads(text))

    async def test_late_ui_gets_snapshot(self):
        robot = await self.open_robot()
        await self.send(robot, {"t": "state", "state": "Idle", "fault": "None"})
        await self.send(robot, {"t": "node", "i": 1, "type": "LeftTurn", "l": 1, "s": 0, "r": 0, "f": 0, "taken": "L", "visits": 1})
        await self.send(robot, {"t": "node", "i": 0, "type": "Straight", "l": 0, "s": 1, "r": 0, "f": 0, "taken": "S", "visits": 1})
        await self.send(robot, {"t": "route", "from": 0, "turns": "SL"})
        await self.send(robot, {"t": "hb", "rssi": -70})
        await asyncio.sleep(0.3)
        ui = await self.open("/ui")
        messages = await self.read_snapshot(ui)
        kinds = [m["t"] for m in messages]
        self.assertEqual(kinds[0], "link")
        self.assertEqual(messages[0]["robot"], 1)
        self.assertIn("state", kinds)
        self.assertEqual([m["i"] for m in messages if m["t"] == "node"], [0, 1])
        routes = [m for m in messages if m["t"] == "route"]
        self.assertEqual(routes, [{"t": "route", "from": 0, "turns": "SL"}])
        self.assertIn("hb", kinds)

    async def test_node_latest_wins(self):
        robot = await self.open_robot()
        await self.send(robot, {"t": "node", "i": 0, "type": "Straight", "l": 0, "s": 1, "r": 0, "f": 0, "taken": "S", "visits": 1})
        await self.send(robot, {"t": "node", "i": 0, "type": "Cross", "l": 1, "s": 1, "r": 1, "f": 0, "taken": "S", "visits": 2})
        await asyncio.sleep(0.3)
        ui = await self.open("/ui")
        messages = await self.read_snapshot(ui)
        nodes = [m for m in messages if m["t"] == "node"]
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0]["type"], "Cross")

    async def test_route_chunks_assembled(self):
        robot = await self.open_robot()
        first = "L" * 128
        second = "R" * 40
        await self.send(robot, {"t": "route", "from": 0, "turns": first})
        await self.send(robot, {"t": "route", "from": 128, "turns": second})
        await asyncio.sleep(0.3)
        ui = await self.open("/ui")
        messages = await self.read_snapshot(ui)
        routes = [m for m in messages if m["t"] == "route"]
        self.assertEqual([r["from"] for r in routes], [0, 128])
        self.assertEqual("".join(r["turns"] for r in routes), first + second)
        self.assertTrue(all(len(r["turns"]) <= 128 for r in routes))

        await self.send(robot, {"t": "route", "from": 0, "turns": "SL"})
        await asyncio.sleep(0.3)
        ui2 = await self.open("/ui")
        messages = await self.read_snapshot(ui2)
        routes = [m for m in messages if m["t"] == "route"]
        self.assertEqual(routes, [{"t": "route", "from": 0, "turns": "SL"}])

    async def test_ui_commands_forwarded(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        for name in ("replay", "stop", "manual", "map"):
            await self.send(ui, {"cmd": name})
            self.assertEqual(json.loads(await asyncio.wait_for(robot.recv(), 3)), {"cmd": name})
        await ui.send('{"cmd":"drive","left":50,"right":-20}')
        self.assertEqual(await asyncio.wait_for(robot.recv(), 3), '{"cmd":"drive","left":50,"right":-20}')

    async def test_drive_clamped(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        await self.send(ui, {"cmd": "drive", "left": 500, "right": -300})
        self.assertEqual(json.loads(await asyncio.wait_for(robot.recv(), 3)), {"cmd": "drive", "left": 100, "right": -100})

    async def test_bad_commands_not_forwarded(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        await ui.send("this is not json")
        await ui.send("[1,2]")
        await self.send(ui, {"cmd": "selfdestruct"})
        await self.send(ui, {"hello": 1})
        await self.send(ui, {"cmd": "drive", "left": "fast", "right": 10})
        await self.send(ui, {"cmd": "drive", "left": 10})
        await self.send(ui, {"cmd": "drive", "left": True, "right": 10})
        await self.no_message(robot)
        await self.send(ui, {"cmd": "stop"})
        self.assertEqual(json.loads(await asyncio.wait_for(robot.recv(), 3)), {"cmd": "stop"})

    async def test_invalid_json_from_robot_ignored(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        await robot.send("{broken")
        await robot.send("42")
        await robot.send('{"t":"msg","text":"still alive"}')
        message = await self.read(ui)
        self.assertEqual(message, {"t": "msg", "text": "still alive"})

    async def test_robot_disconnect_broadcasts_link_0(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        await robot.close()
        message, _ = await self.read_until(ui, "link")
        self.assertEqual(message["robot"], 0)

    async def test_new_robot_replaces_old(self):
        ui = await self.open_ui()
        old = await self.open_robot(ui)
        new = await self.open_robot()
        await asyncio.wait_for(old.wait_closed(), 3)
        await self.send(new, {"t": "msg", "text": "from new"})
        message, _ = await self.read_until(ui, "msg")
        self.assertEqual(message["text"], "from new")
        await self.send(ui, {"cmd": "stop"})
        self.assertEqual(json.loads(await asyncio.wait_for(new.recv(), 3)), {"cmd": "stop"})

    async def test_run_saved_and_served(self):
        ui = await self.open_ui()
        robot = await self.open_robot(ui)
        await self.send(ui, {"cmd": "explore"})
        await asyncio.wait_for(robot.recv(), 3)
        await self.send(robot, {"t": "state", "state": "FollowLine", "fault": "None"})
        await self.send(robot, {"t": "node", "i": 0, "type": "Straight", "l": 0, "s": 1, "r": 0, "f": 0, "taken": "S", "visits": 1})
        await self.send(robot, {"t": "msg", "text": "hello"})
        await self.send(robot, {"t": "route", "from": 0, "turns": "S"})
        message, _ = await self.read_until(ui, "runs")
        names = message["names"].split(",")
        self.assertEqual(len(names), 1)
        self.assertRegex(names[0], r"^run-\d{8}-\d{6}\.json$")
        self.assertTrue((self.runs_dir / names[0]).is_file())
        status, content_type, body = await asyncio.to_thread(fetch, "http://127.0.0.1:%d/runs/%s" % (self.port, names[0]))
        self.assertEqual(status, 200)
        self.assertIn("json", content_type)
        run = json.loads(body)
        self.assertEqual(run["route"], "S")
        self.assertEqual(len(run["nodes"]), 1)
        self.assertEqual(run["messages"][0]["text"], "hello")
        late = await self.open("/ui")
        snapshot = await self.read_snapshot(late)
        self.assertEqual(snapshot[-1], {"t": "runs", "names": names[0]})

    async def test_run_path_traversal_rejected(self):
        secret = self.runs_dir.parent / "secret.json"
        secret.write_text("{}")
        try:
            base = "http://127.0.0.1:%d" % self.port
            for path in ("/runs/../secret.json", "/runs/..%2Fsecret.json", "/runs/%2e%2e/secret.json", "/runs/secret.json", "/runs/", "/runs/run-1.json"):
                status, _, _ = await asyncio.to_thread(fetch, base + path)
                self.assertEqual(status, 404, path)
        finally:
            secret.unlink()

    async def test_simulator_explore(self):
        sim = Simulator(step_delay=0.01)
        url = "ws://127.0.0.1:%d/robot" % self.port
        task = asyncio.create_task(sim.run(url))
        try:
            ui = await self.open("/ui")
            snapshot = await self.read_snapshot(ui)
            if snapshot[0]["robot"] != 1:
                await self.read_until(ui, "link")
            await self.send(ui, {"cmd": "explore"})
            node_ids = set()
            route_text = ""
            run_names = ""
            while not (route_text and run_names):
                message = await self.read(ui, 10)
                if message["t"] == "node":
                    node_ids.add(message["i"])
                elif message["t"] == "route":
                    route_text = message["turns"]
                elif message["t"] == "runs":
                    run_names = message["names"]
            self.assertGreaterEqual(len(node_ids), 10)
            self.assertTrue(route_text)
            self.assertEqual(len(run_names.split(",")), 1)
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass


if __name__ == "__main__":
    unittest.main()
