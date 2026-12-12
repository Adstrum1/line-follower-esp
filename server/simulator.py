import argparse
import asyncio
import json
import math

import websockets
from websockets.asyncio.client import connect

MAZE = [
    ("Straight", 0, 1, 0, 0, "S"),
    ("LeftTurn", 1, 0, 0, 0, "L"),
    ("TJunction", 1, 0, 1, 0, "L"),
    ("DeadEnd", 0, 0, 0, 0, "B"),
    ("TJunction", 0, 1, 0, 0, "S"),
    ("RightTurn", 0, 0, 1, 0, "R"),
    ("Cross", 1, 1, 1, 0, "S"),
    ("TJunction", 1, 0, 1, 0, "R"),
    ("LeftTurn", 1, 0, 0, 0, "L"),
    ("TJunction", 1, 0, 1, 0, "R"),
    ("Finish", 0, 0, 0, 1, "S"),
]
VISITS = {4: 2}
OPTIMIZED_ROUTE = "SLRRSRLR"


class Simulator:
    def __init__(self, step_delay=0.5):
        self.step_delay = step_delay
        self.ws = None
        self.nodes = []
        self.route = ""
        self.state = "Idle"
        self.task = None
        self.tick = 0

    async def send(self, data):
        if self.ws is None:
            return
        try:
            await self.ws.send(json.dumps(data, separators=(",", ":")))
        except websockets.ConnectionClosed:
            pass

    async def set_state(self, state, fault="None"):
        self.state = state
        await self.send({"t": "state", "state": state, "fault": fault})

    async def say(self, text):
        print("sim:", text)
        await self.send({"t": "msg", "text": text})

    async def send_map(self):
        for node in self.nodes:
            await self.send(node)
        if self.route:
            await self.send({"t": "route", "from": 0, "turns": self.route})

    async def heartbeat_loop(self):
        while True:
            await self.send({"t": "hb", "rssi": -55 - self.tick % 10})
            await asyncio.sleep(3)

    async def frame_loop(self):
        while True:
            self.tick += 1
            pos = int(math.sin(self.tick / 8) * 900)
            sensor = max(0, min(4, round((pos + 1000) / 500)))
            mask = 1 << sensor
            lost = 1 if self.state == "Idle" and self.tick % 50 == 0 else 0
            await self.send({"t": "frame", "mask": mask, "pos": pos, "lost": lost})
            await asyncio.sleep(0.1)

    async def explore(self):
        self.nodes = []
        self.route = ""
        await self.set_state("Calibrating")
        await self.say("calibrating")
        await asyncio.sleep(self.step_delay * 2)
        await self.say("calibration ok")
        for i, row in enumerate(MAZE):
            await self.set_state("FollowLine")
            await asyncio.sleep(self.step_delay)
            await self.set_state("NodeAdvance")
            await asyncio.sleep(self.step_delay / 2)
            node_type, left, straight, right, finish, taken = row
            node = {
                "t": "node",
                "i": i,
                "type": node_type,
                "l": left,
                "s": straight,
                "r": right,
                "f": finish,
                "taken": taken,
                "visits": VISITS.get(i, 1),
            }
            self.nodes.append(node)
            await self.send(node)
            if node_type == "DeadEnd":
                await self.say("dead end, turning around")
            if node_type == "Finish":
                await self.say("finish found")
                break
            await self.set_state("Turning")
            await asyncio.sleep(self.step_delay / 2)
        await self.say("optimizing route")
        self.route = OPTIMIZED_ROUTE
        await self.send({"t": "route", "from": 0, "turns": self.route})
        await self.set_state("Idle")

    async def replay(self):
        await self.say("replay started")
        for turn in self.route:
            await self.set_state("FollowLine")
            await asyncio.sleep(self.step_delay)
            await self.set_state("Turning")
            await asyncio.sleep(self.step_delay / 2)
        await self.say("replay done")
        await self.set_state("Idle")

    def start_task(self, coroutine):
        self.cancel_task()
        self.task = asyncio.create_task(coroutine)

    def cancel_task(self):
        if self.task is not None and not self.task.done():
            self.task.cancel()
        self.task = None

    async def handle(self, text):
        try:
            data = json.loads(text)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        cmd = data.get("cmd")
        if cmd == "explore":
            self.start_task(self.explore())
        elif cmd == "replay":
            self.start_task(self.replay())
        elif cmd == "stop":
            self.cancel_task()
            await self.set_state("Idle")
        elif cmd == "manual":
            self.cancel_task()
            await self.set_state("Manual")
        elif cmd == "drive":
            print("drive", data.get("left"), data.get("right"))
        elif cmd == "map":
            await self.send_map()

    async def session(self, ws):
        self.ws = ws
        helpers = [asyncio.create_task(self.heartbeat_loop()), asyncio.create_task(self.frame_loop())]
        try:
            await self.set_state(self.state)
            await self.send_map()
            async for text in ws:
                await self.handle(text)
        finally:
            self.ws = None
            for helper in helpers:
                helper.cancel()
            self.cancel_task()

    async def run(self, url):
        while True:
            try:
                async with connect(url) as ws:
                    print("sim: connected to", url)
                    await self.session(ws)
            except (OSError, websockets.WebSocketException):
                pass
            print("sim: disconnected, retrying in 2 s")
            await asyncio.sleep(2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="ws://localhost:8765/robot")
    args = parser.parse_args()
    try:
        asyncio.run(Simulator().run(args.url))
    except KeyboardInterrupt:
        pass
