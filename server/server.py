import argparse
import asyncio
import json
import logging
import re
from collections import deque
from datetime import datetime
from pathlib import Path

import websockets
from websockets.asyncio.server import serve

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
DEFAULT_RUNS_DIR = BASE_DIR / "runs"

STATIC_FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "application/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}

SIMPLE_COMMANDS = ("explore", "replay", "stop", "manual", "map")
RUN_NAME = re.compile(r"^run-\d{8}-\d{6}\.json$")
CHUNK_SIZE = 128

log = logging.getLogger("robot-server")


def to_json(data):
    return json.dumps(data, separators=(",", ":"))


def now_text():
    return datetime.now().strftime("%H:%M:%S")


def clamp_speed(value):
    return int(max(-100, min(100, round(value))))


def is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


class Hub:
    def __init__(self, runs_dir):
        self.runs_dir = Path(runs_dir)
        self.robot = None
        self.ui_clients = set()
        self.state = None
        self.hb = None
        self.frame = None
        self.nodes = {}
        self.route = None
        self.events = deque(maxlen=200)
        self.run = None
        self.run_name = None

    def add_event(self, text):
        self.events.append(now_text() + " " + text)

    def broadcast(self, text):
        websockets.broadcast(self.ui_clients, text)

    def list_runs(self):
        if not self.runs_dir.is_dir():
            return []
        return sorted(p.name for p in self.runs_dir.glob("run-*.json") if RUN_NAME.match(p.name))

    def runs_message(self):
        return to_json({"t": "runs", "names": ",".join(self.list_runs())})

    def start_run(self):
        self.finish_run()
        started = datetime.now()
        self.run_name = "run-" + started.strftime("%Y%m%d-%H%M%S") + ".json"
        self.run = {
            "started": started.isoformat(timespec="seconds"),
            "nodes": {},
            "route": "",
            "states": [],
            "messages": [],
        }

    def save_run(self):
        if self.run is None:
            return
        if not self.run["nodes"] and not self.run["route"]:
            return
        data = dict(self.run)
        data["nodes"] = [self.run["nodes"][i] for i in sorted(self.run["nodes"])]
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        path = self.runs_dir / self.run_name
        path.write_text(json.dumps(data), encoding="utf-8")
        log.info("run saved: %s", path.name)
        self.broadcast(self.runs_message())

    def finish_run(self):
        self.save_run()
        self.run = None
        self.run_name = None

    def snapshot(self):
        messages = [to_json({"t": "link", "robot": 1 if self.robot else 0})]
        if self.state is not None:
            messages.append(self.state)
        for i in sorted(self.nodes):
            messages.append(to_json(self.nodes[i]))
        if self.route is not None:
            start = 0
            while True:
                messages.append(to_json({"t": "route", "from": start, "turns": self.route[start:start + CHUNK_SIZE]}))
                start += CHUNK_SIZE
                if start >= len(self.route):
                    break
        if self.hb is not None:
            messages.append(self.hb)
        messages.append(self.runs_message())
        return messages

    def handle_robot_message(self, text, data):
        kind = data.get("t")
        if kind == "hb":
            self.hb = text
        elif kind == "state":
            self.state = text
            self.add_event("state " + str(data.get("state")) + " fault " + str(data.get("fault")))
            if self.run is not None:
                self.run["states"].append({"time": now_text(), "state": data.get("state"), "fault": data.get("fault")})
        elif kind == "frame":
            self.frame = text
        elif kind == "node":
            if not isinstance(data.get("i"), int):
                return False
            self.nodes[data["i"]] = data
            if self.run is not None:
                self.run["nodes"][data["i"]] = data
        elif kind == "route":
            start = data.get("from")
            turns = data.get("turns")
            if not isinstance(start, int) or not isinstance(turns, str) or start < 0:
                return False
            if start == 0:
                self.route = turns
            elif self.route is not None and start <= len(self.route):
                self.route = self.route[:start] + turns
            else:
                return False
            if self.run is not None:
                self.run["route"] = self.route
                self.save_run()
        elif kind == "msg":
            self.add_event("msg " + str(data.get("text")))
            if self.run is not None:
                self.run["messages"].append({"time": now_text(), "text": data.get("text")})
        return "t" in data

    def command_to_robot(self, data):
        cmd = data.get("cmd")
        if cmd in SIMPLE_COMMANDS:
            return {"cmd": cmd}
        if cmd == "drive":
            left = data.get("left")
            right = data.get("right")
            if is_number(left) and is_number(right):
                return {"cmd": "drive", "left": clamp_speed(left), "right": clamp_speed(right)}
        return None

    async def robot_handler(self, connection):
        old = self.robot
        self.robot = connection
        log.info("robot connected")
        if old is not None:
            await old.close()
        self.broadcast(to_json({"t": "link", "robot": 1}))
        try:
            async for text in connection:
                if not isinstance(text, str):
                    continue
                try:
                    data = json.loads(text)
                except ValueError:
                    continue
                if not isinstance(data, dict):
                    continue
                if self.handle_robot_message(text, data):
                    self.broadcast(text)
        except websockets.ConnectionClosed:
            pass
        finally:
            if self.robot is connection:
                self.robot = None
                log.info("robot disconnected")
                self.add_event("robot disconnected")
                self.finish_run()
                self.broadcast(to_json({"t": "link", "robot": 0}))

    async def ui_handler(self, connection):
        self.ui_clients.add(connection)
        log.info("ui connected (%d)", len(self.ui_clients))
        try:
            for message in self.snapshot():
                await connection.send(message)
            async for text in connection:
                try:
                    data = json.loads(text)
                except ValueError:
                    continue
                if not isinstance(data, dict):
                    continue
                command = self.command_to_robot(data)
                if command is None:
                    continue
                if command["cmd"] == "explore":
                    self.start_run()
                    self.nodes = {}
                    self.route = None
                if self.robot is not None:
                    await self.robot.send(to_json(command))
        except websockets.ConnectionClosed:
            pass
        finally:
            self.ui_clients.discard(connection)
            log.info("ui disconnected (%d)", len(self.ui_clients))

    async def handler(self, connection):
        path = connection.request.path.split("?")[0]
        if path == "/robot":
            await self.robot_handler(connection)
        elif path == "/ui":
            await self.ui_handler(connection)
        else:
            await connection.close(1008)

    def process_request(self, connection, request):
        path = request.path.split("?")[0]
        if path in ("/robot", "/ui"):
            return None
        if path in STATIC_FILES:
            file_name, content_type = STATIC_FILES[path]
            file_path = STATIC_DIR / file_name
            if not file_path.is_file():
                return connection.respond(404, "not found\n")
            return self.make_response(connection, file_path.read_text(encoding="utf-8"), content_type)
        if path.startswith("/runs/"):
            name = path[len("/runs/"):]
            if not RUN_NAME.match(name):
                return connection.respond(404, "not found\n")
            file_path = self.runs_dir / name
            if not file_path.is_file():
                return connection.respond(404, "not found\n")
            return self.make_response(connection, file_path.read_text(encoding="utf-8"), "application/json")
        return connection.respond(404, "not found\n")

    def make_response(self, connection, text, content_type):
        response = connection.respond(200, text)
        del response.headers["Content-Type"]
        response.headers["Content-Type"] = content_type
        response.headers["Cache-Control"] = "no-cache"
        return response


async def start(host="0.0.0.0", port=8765, runs_dir=DEFAULT_RUNS_DIR):
    hub = Hub(runs_dir)
    server = await serve(hub.handler, host, port, process_request=hub.process_request)
    server.hub = hub
    log.info("listening on %s:%s", host, port)
    return server


async def main(host="0.0.0.0", port=8765, runs_dir=DEFAULT_RUNS_DIR):
    server = await start(host, port, runs_dir)
    await server.serve_forever()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    try:
        asyncio.run(main(args.host, args.port))
    except KeyboardInterrupt:
        pass
