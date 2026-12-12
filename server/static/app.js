const TYPE_COLORS = {
  Straight: "#8d99a6",
  LeftTurn: "#4ea1ff",
  RightTurn: "#ffb84e",
  TJunction: "#7f8cff",
  LeftBranch: "#3fd0c8",
  RightBranch: "#ff7aa8",
  Cross: "#e056fd",
  DeadEnd: "#ff5252",
  Finish: "#ffd700",
  Wide: "#c98a5a",
  Ambiguous: "#ffffff"
};

const DIRS = [[0, 1], [1, 0], [0, -1], [-1, 0]];
const TURN_STEPS = { L: 3, S: 0, R: 1, B: 2 };
const MAX_LOG_LINES = 200;
const POS_RANGE = 1000;

let socket = null;
let nodes = {};
let route = "";
let lastState = "";
let lastFault = "";
let robotLinked = null;
let manualOn = false;
let driveTimer = null;
let drawPending = false;
let compareNodes = {};
let compareRoute = "";
let selectedRun = "";
let runNames = "";

const graphCanvas = document.getElementById("graph");
const compareCanvas = document.getElementById("compare");
const logBox = document.getElementById("log");
const joyBase = document.getElementById("joyBase");
const joyKnob = document.getElementById("joyKnob");
const speedInput = document.getElementById("speed");

const keys = { forward: 0, back: 0, left: 0, right: 0 };
const joy = { x: 0, y: 0 };

function addLog(text) {
  const line = document.createElement("div");
  const time = document.createElement("span");
  time.className = "logTime";
  time.textContent = new Date().toLocaleTimeString();
  line.appendChild(time);
  line.appendChild(document.createTextNode(text));
  logBox.appendChild(line);
  while (logBox.children.length > MAX_LOG_LINES) {
    logBox.removeChild(logBox.firstChild);
  }
  logBox.scrollTop = logBox.scrollHeight;
}

function setBadge(id, text, ok) {
  const badge = document.getElementById(id);
  badge.textContent = text;
  badge.className = ok ? "badge ok" : "badge";
}

function send(data) {
  if (socket && socket.readyState === WebSocket.OPEN) {
    socket.send(JSON.stringify(data));
  }
}

function connect() {
  const protocol = location.protocol === "https:" ? "wss://" : "ws://";
  socket = new WebSocket(protocol + location.host + "/ui");
  socket.onopen = function () {
    nodes = {};
    route = "";
    setBadge("uiLink", "server: on", true);
    addLog("connected to server");
    requestDraw();
  };
  socket.onclose = function () {
    setBadge("uiLink", "server: off", false);
    setBadge("robotLink", "robot: off", false);
    robotLinked = null;
    addLog("server connection lost");
    setTimeout(connect, 2000);
  };
  socket.onmessage = function (event) {
    let data;
    try {
      data = JSON.parse(event.data);
    } catch (e) {
      return;
    }
    handleMessage(data);
  };
}

function handleMessage(data) {
  if (data.t === "link") {
    const linked = data.robot === 1;
    setBadge("robotLink", linked ? "robot: on" : "robot: off", linked);
    if (robotLinked !== linked) {
      addLog(linked ? "robot connected" : "robot disconnected");
    }
    robotLinked = linked;
  } else if (data.t === "hb") {
    document.getElementById("rssi").textContent = "rssi: " + data.rssi + " dBm";
  } else if (data.t === "state") {
    showState(data);
  } else if (data.t === "frame") {
    showFrame(data);
  } else if (data.t === "node") {
    if (data.i === 0) {
      nodes = {};
    }
    nodes[data.i] = data;
    requestDraw();
  } else if (data.t === "route") {
    if (data.from === 0) {
      route = data.turns;
    } else {
      route = route.slice(0, data.from) + data.turns;
    }
    requestDraw();
  } else if (data.t === "msg") {
    addLog(data.text);
  } else if (data.t === "runs") {
    showRuns(data.names);
  }
}

function showState(data) {
  document.getElementById("state").textContent = data.state;
  const faultBox = document.getElementById("fault");
  faultBox.textContent = data.fault;
  faultBox.style.color = data.fault === "None" ? "" : "#ff6b6b";
  if (data.state !== lastState || data.fault !== lastFault) {
    addLog("state: " + data.state + ", fault: " + data.fault);
  }
  lastState = data.state;
  lastFault = data.fault;
}

function showFrame(data) {
  const boxes = document.querySelectorAll(".sensor");
  for (let i = 0; i < boxes.length; i++) {
    if (data.mask & (1 << i)) {
      boxes[i].classList.add("on");
    } else {
      boxes[i].classList.remove("on");
    }
  }
  let fraction = (data.pos + POS_RANGE) / (2 * POS_RANGE);
  fraction = Math.max(0, Math.min(1, fraction));
  document.getElementById("posMark").style.left = fraction * 100 + "%";
  document.getElementById("posText").textContent = data.pos;
  const lost = document.getElementById("lost");
  if (data.lost) {
    lost.classList.add("on");
  } else {
    lost.classList.remove("on");
  }
}

function showRuns(names) {
  runNames = names;
  const box = document.getElementById("runs");
  box.innerHTML = "";
  const list = names.split(",").filter(function (name) {
    return name !== "";
  });
  list.forEach(function (name) {
    const button = document.createElement("button");
    button.textContent = name.replace("run-", "").replace(".json", "");
    if (name === selectedRun) {
      button.className = "active";
    }
    button.onclick = function () {
      loadRun(name);
    };
    box.appendChild(button);
  });
}

function loadRun(name) {
  fetch("/runs/" + name)
    .then(function (response) {
      return response.json();
    })
    .then(function (run) {
      compareNodes = {};
      run.nodes.forEach(function (node) {
        compareNodes[node.i] = node;
      });
      compareRoute = run.route;
      selectedRun = name;
      document.getElementById("runTitle").textContent = name + " (" + run.nodes.length + " nodes, route " + run.route.length + ")";
      showRuns(runNames);
      requestDraw();
    })
    .catch(function () {
      addLog("could not load " + name);
    });
}

function layoutNodes(nodeMap) {
  const indexes = Object.keys(nodeMap).map(Number).sort(function (a, b) {
    return a - b;
  });
  const cells = {};
  const path = [];
  let x = 0;
  let y = 0;
  let heading = 0;
  indexes.forEach(function (index, n) {
    const node = nodeMap[index];
    if (n > 0) {
      x += DIRS[heading][0];
      y += DIRS[heading][1];
    }
    const key = x + "," + y;
    if (!cells[key]) {
      cells[key] = { x: x, y: y, node: node, visits: node.visits, exits: [] };
    } else if (node.visits > cells[key].visits) {
      cells[key].visits = node.visits;
    }
    if (node.l) {
      cells[key].exits.push((heading + 3) % 4);
    }
    if (node.s) {
      cells[key].exits.push(heading);
    }
    if (node.r) {
      cells[key].exits.push((heading + 1) % 4);
    }
    path.push([x, y]);
    heading = (heading + (TURN_STEPS[node.taken] || 0)) % 4;
  });
  return { cells: cells, path: path, last: path.length ? path[path.length - 1] : null };
}

function layoutRoute(turns) {
  const points = [[0, 0]];
  let x = 0;
  let y = 0;
  let heading = 0;
  for (let i = 0; i < turns.length; i++) {
    heading = (heading + (TURN_STEPS[turns[i]] || 0)) % 4;
    x += DIRS[heading][0];
    y += DIRS[heading][1];
    points.push([x, y]);
  }
  return points;
}

function drawGraph(canvas, nodeMap, turns) {
  canvas.width = canvas.clientWidth;
  canvas.height = canvas.clientHeight;
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const layout = layoutNodes(nodeMap);
  const routePoints = layoutRoute(turns);
  const cellList = Object.values(layout.cells);
  if (cellList.length === 0) {
    ctx.fillStyle = "#667";
    ctx.font = "14px Arial";
    ctx.textAlign = "center";
    ctx.fillText("no nodes yet", canvas.width / 2, canvas.height / 2);
    return;
  }
  let minX = 0, maxX = 0, minY = 0, maxY = 0;
  const allPoints = layout.path.concat(turns.length ? routePoints : []);
  allPoints.forEach(function (p) {
    minX = Math.min(minX, p[0]);
    maxX = Math.max(maxX, p[0]);
    minY = Math.min(minY, p[1]);
    maxY = Math.max(maxY, p[1]);
  });
  const pad = Math.min(canvas.width, canvas.height) * 0.12 + 10;
  const spanX = Math.max(1, maxX - minX);
  const spanY = Math.max(1, maxY - minY);
  const scale = Math.min(90, (canvas.width - 2 * pad) / spanX, (canvas.height - 2 * pad) / spanY);
  const offsetX = (canvas.width - spanX * scale) / 2;
  const offsetY = (canvas.height - spanY * scale) / 2;
  function toX(gx) {
    return offsetX + (gx - minX) * scale;
  }
  function toY(gy) {
    return canvas.height - offsetY - (gy - minY) * scale;
  }
  const radius = Math.max(5, scale * 0.2);

  ctx.lineCap = "round";
  ctx.lineJoin = "round";

  ctx.strokeStyle = "#666e78";
  ctx.lineWidth = Math.max(2, radius * 0.4);
  ctx.beginPath();
  layout.path.forEach(function (p, n) {
    if (n === 0) {
      ctx.moveTo(toX(p[0]), toY(p[1]));
    } else {
      ctx.lineTo(toX(p[0]), toY(p[1]));
    }
  });
  ctx.stroke();

  if (turns.length > 0) {
    ctx.strokeStyle = "#2ecc71";
    ctx.lineWidth = Math.max(3, radius * 0.7);
    ctx.globalAlpha = 0.75;
    ctx.beginPath();
    routePoints.forEach(function (p, n) {
      if (n === 0) {
        ctx.moveTo(toX(p[0]), toY(p[1]));
      } else {
        ctx.lineTo(toX(p[0]), toY(p[1]));
      }
    });
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  ctx.strokeStyle = "#aab4c0";
  ctx.lineWidth = Math.max(1.5, radius * 0.25);
  cellList.forEach(function (cell) {
    cell.exits.forEach(function (dir) {
      ctx.beginPath();
      ctx.moveTo(toX(cell.x), toY(cell.y));
      ctx.lineTo(toX(cell.x) + DIRS[dir][0] * scale * 0.4, toY(cell.y) - DIRS[dir][1] * scale * 0.4);
      ctx.stroke();
    });
  });

  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  cellList.forEach(function (cell) {
    const cx = toX(cell.x);
    const cy = toY(cell.y);
    ctx.fillStyle = TYPE_COLORS[cell.node.type] || "#888";
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#101216";
    ctx.font = "bold " + Math.round(radius * 0.9) + "px Arial";
    ctx.fillText(cell.node.i, cx, cy);
    if (cell.visits > 1) {
      ctx.fillStyle = "#ffffff";
      ctx.font = Math.round(radius * 0.8) + "px Arial";
      ctx.fillText("x" + cell.visits, cx + radius, cy - radius);
    }
  });

  if (layout.last) {
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(toX(layout.last[0]), toY(layout.last[1]), radius + 4, 0, Math.PI * 2);
    ctx.stroke();
  }
}

function redraw() {
  drawPending = false;
  drawGraph(graphCanvas, nodes, route);
  drawGraph(compareCanvas, compareNodes, compareRoute);
}

function requestDraw() {
  if (!drawPending) {
    drawPending = true;
    requestAnimationFrame(redraw);
  }
}

function makeLegend() {
  const legend = document.getElementById("legend");
  Object.keys(TYPE_COLORS).forEach(function (type) {
    const item = document.createElement("span");
    item.className = "legendItem";
    const swatch = document.createElement("span");
    swatch.className = "swatch";
    swatch.style.background = TYPE_COLORS[type];
    item.appendChild(swatch);
    item.appendChild(document.createTextNode(type));
    legend.appendChild(item);
  });
  const routeItem = document.createElement("span");
  routeItem.className = "legendItem";
  const line = document.createElement("span");
  line.className = "swatch";
  line.style.background = "#2ecc71";
  routeItem.appendChild(line);
  routeItem.appendChild(document.createTextNode("optimized route"));
  legend.appendChild(routeItem);
}

function clamp(value, low, high) {
  return Math.max(low, Math.min(high, value));
}

function computeDrive() {
  const forward = clamp(keys.forward - keys.back + joy.y, -1, 1);
  const turn = clamp(keys.right - keys.left + joy.x, -1, 1);
  let left = forward + turn;
  let right = forward - turn;
  const biggest = Math.max(Math.abs(left), Math.abs(right), 1);
  const maxSpeed = Number(speedInput.value);
  left = Math.round((left / biggest) * maxSpeed);
  right = Math.round((right / biggest) * maxSpeed);
  return { left: left, right: right };
}

function sendDrive() {
  const drive = computeDrive();
  send({ cmd: "drive", left: drive.left, right: drive.right });
}

function setManual(on) {
  manualOn = on;
  const button = document.getElementById("btnManual");
  button.textContent = on ? "Manual: on" : "Manual: off";
  button.classList.toggle("on", on);
  document.getElementById("manualBox").classList.toggle("show", on);
  if (on) {
    send({ cmd: "manual" });
    driveTimer = setInterval(sendDrive, 100);
  } else {
    clearInterval(driveTimer);
    driveTimer = null;
    send({ cmd: "drive", left: 0, right: 0 });
    send({ cmd: "stop" });
  }
}

function setKey(event, value) {
  const name = event.key.toLowerCase();
  let handled = true;
  if (name === "w" || name === "arrowup") {
    keys.forward = value;
  } else if (name === "s" || name === "arrowdown") {
    keys.back = value;
  } else if (name === "a" || name === "arrowleft") {
    keys.left = value;
  } else if (name === "d" || name === "arrowright") {
    keys.right = value;
  } else {
    handled = false;
  }
  if (handled && manualOn) {
    event.preventDefault();
  }
}

function moveJoystick(event) {
  const rect = joyBase.getBoundingClientRect();
  const radius = rect.width / 2;
  let dx = event.clientX - (rect.left + radius);
  let dy = event.clientY - (rect.top + radius);
  const distance = Math.sqrt(dx * dx + dy * dy);
  if (distance > radius) {
    dx = (dx / distance) * radius;
    dy = (dy / distance) * radius;
  }
  joy.x = dx / radius;
  joy.y = -dy / radius;
  joyKnob.style.left = radius + dx - joyKnob.offsetWidth / 2 + "px";
  joyKnob.style.top = radius + dy - joyKnob.offsetHeight / 2 + "px";
}

function releaseJoystick() {
  joy.x = 0;
  joy.y = 0;
  joyKnob.style.left = "";
  joyKnob.style.top = "";
}

joyBase.addEventListener("pointerdown", function (event) {
  joyBase.setPointerCapture(event.pointerId);
  moveJoystick(event);
});
joyBase.addEventListener("pointermove", function (event) {
  if (joyBase.hasPointerCapture(event.pointerId)) {
    moveJoystick(event);
  }
});
joyBase.addEventListener("pointerup", releaseJoystick);
joyBase.addEventListener("pointercancel", releaseJoystick);

document.addEventListener("keydown", function (event) {
  setKey(event, 1);
});
document.addEventListener("keyup", function (event) {
  setKey(event, 0);
});
window.addEventListener("blur", function () {
  keys.forward = 0;
  keys.back = 0;
  keys.left = 0;
  keys.right = 0;
});

speedInput.addEventListener("input", function () {
  document.getElementById("speedText").textContent = speedInput.value;
});

document.getElementById("btnExplore").onclick = function () {
  nodes = {};
  route = "";
  requestDraw();
  send({ cmd: "explore" });
};
document.getElementById("btnReplay").onclick = function () {
  send({ cmd: "replay" });
};
document.getElementById("btnStop").onclick = function () {
  if (manualOn) {
    setManual(false);
  } else {
    send({ cmd: "stop" });
  }
};
document.getElementById("btnMap").onclick = function () {
  send({ cmd: "map" });
};
document.getElementById("btnManual").onclick = function () {
  setManual(!manualOn);
};

window.addEventListener("resize", requestDraw);

makeLegend();
connect();
requestDraw();
