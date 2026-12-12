#include "core/RemoteInterfaces.h"
#include "hal/NetHalInterfaces.h"
#include "include/Config.h"
#include "include/RemoteControl.h"
#include "include/RemoteTelemetry.h"
#include "include/ServerLink.h"
#include "include/WifiManager.h"
#include <stdio.h>
#include <string.h>

using namespace lf;

static int g_failures = 0;

#define CHECK(cond) \
    do { \
        if (!(cond)) { \
            printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++; \
        } \
    } while (0)

#define CHECK_STR(actual, expected) checkStr(__FILE__, __LINE__, (actual), (expected))

static void checkStr(const char* file, int line, const char* actual, const char* expected) {
    if (strcmp(actual, expected) != 0) {
        printf("%s:%d: expected [%s] got [%s]\n", file, line, expected, actual);
        g_failures++;
    }
}

static bool startsWith(const char* text, const char* prefix) {
    return strncmp(text, prefix, strlen(prefix)) == 0;
}

constexpr size_t kMaxMessages = 128;
constexpr size_t kMessageSize = 256;

struct MessageLog {
    char text[kMaxMessages][kMessageSize];
    size_t len[kMaxMessages];
    size_t count = 0;

    bool add(const char* data, size_t n) {
        if (count >= kMaxMessages || n >= kMessageSize) { return false; }
        memcpy(text[count], data, n);
        text[count][n] = '\0';
        len[count] = n;
        count++;
        return true;
    }
    void clear() { count = 0; }
};

struct Inbox {
    char text[kMaxMessages][kMessageSize];
    size_t len[kMaxMessages];
    size_t count = 0;
    size_t head = 0;

    void push(const char* data, size_t n) {
        if (count >= kMaxMessages) { return; }
        if (n >= kMessageSize) { n = kMessageSize - 1; }
        memcpy(text[count], data, n);
        len[count] = n;
        count++;
    }
    void pushText(const char* data) { push(data, strlen(data)); }
    bool pop(char* buf, size_t maxLen, size_t& n) {
        if (head >= count) { return false; }
        n = len[head];
        if (n > maxLen) { n = maxLen; }
        memcpy(buf, text[head], n);
        head++;
        return true;
    }
    size_t remaining() const { return count - head; }
    void clear() {
        count = 0;
        head = 0;
    }
};

class FakeWifiHal final : public IWifiHal {
 public:
    void setCredentials(const char* ssid, const char* password) override {
        credCalls++;
        snprintf(ssid_, sizeof(ssid_), "%s", ssid);
        snprintf(password_, sizeof(password_), "%s", password);
    }
    void setConnectEnabled(bool enabled) override {
        if (enabled) { connectCalls++; } else { disconnectCalls++; }
    }
    bool getConnected() const override { return connected; }
    int8_t getRssi() const override { return connected ? rssi : static_cast<int8_t>(0); }

    int credCalls = 0;
    int connectCalls = 0;
    int disconnectCalls = 0;
    bool connected = false;
    int8_t rssi = -55;
    char ssid_[32] = {};
    char password_[32] = {};
};

class FakeWebSocketHal final : public IWebSocketHal {
 public:
    void setUri(const char* uri) override {
        uriCalls++;
        snprintf(uri_, sizeof(uri_), "%s", uri);
    }
    void setOpenEnabled(bool enabled) override {
        if (enabled) {
            openCalls++;
        } else {
            closeCalls++;
            open = false;
        }
    }
    bool getOpen() const override { return open; }
    bool send(const char* data, size_t len) override {
        if (!open || sent.count >= sendCapacity) { return false; }
        return sent.add(data, len);
    }
    size_t receive(char* buf, size_t maxLen) override {
        size_t n = 0;
        if (!inbox.pop(buf, maxLen, n)) { return 0; }
        return n;
    }

    int uriCalls = 0;
    int openCalls = 0;
    int closeCalls = 0;
    bool open = false;
    size_t sendCapacity = kMaxMessages;
    char uri_[96] = {};
    MessageLog sent;
    Inbox inbox;
};

class FakeWifiManager final : public IWifiManager {
 public:
    void update(uint32_t) override {}
    bool isConnected() const override { return connected; }
    int8_t getRssi() const override { return rssi; }

    bool connected = false;
    int8_t rssi = -61;
};

class FakeServerLink final : public IServerLink {
 public:
    void update(uint32_t) override {}
    bool isConnected() const override { return connected; }
    bool send(const char* message, size_t len) override {
        if (!connected || sent.count >= sendCapacity) { return false; }
        return sent.add(message, len);
    }
    bool receive(char* buf, size_t maxLen) override {
        if (maxLen == 0) { return false; }
        size_t n = 0;
        if (!inbox.pop(buf, maxLen - 1, n)) { return false; }
        buf[n] = '\0';
        return true;
    }
    bool takeReconnected() override {
        const bool value = reconnected;
        reconnected = false;
        return value;
    }

    bool connected = false;
    bool reconnected = false;
    size_t sendCapacity = kMaxMessages;
    MessageLog sent;
    Inbox inbox;
};

class FakeRoute final : public IRouteManager {
 public:
    void clear() override {
        turnCount = 0;
        nodes = 0;
    }
    bool record(Turn t) override {
        if (turnCount >= kMaxTurns) { return false; }
        turns[turnCount++] = t;
        return true;
    }
    size_t size() const override { return turnCount; }
    Turn at(size_t index) const override { return turns[index]; }
    bool hasRoute() const override { return turnCount > 0; }
    bool isOverflowed() const override { return false; }
    bool recordNode(const NodeInfo& node) override {
        if (nodes >= kMaxNodes) { return false; }
        nodeList[nodes++] = node;
        return true;
    }
    size_t nodeCount() const override { return nodes; }
    const NodeInfo& getNode(size_t index) const override { return nodeList[index]; }
    void markNodeVisited(size_t) override {}
    void beginReplay() override {}
    bool nextReplayTurn(Turn&) override { return false; }
    size_t replayRemaining() const override { return 0; }
    bool save() override { return true; }
    bool load() override { return true; }
    void describe(char* buf, size_t len) const override {
        if (len > 0) { buf[0] = '\0'; }
    }

    static constexpr size_t kMaxTurns = 512;
    static constexpr size_t kMaxNodes = 64;
    Turn turns[kMaxTurns] = {};
    size_t turnCount = 0;
    NodeInfo nodeList[kMaxNodes] = {};
    size_t nodes = 0;
};

static Turn turnFromIndex(size_t i) {
    static const Turn kTurns[4] = {Turn::Left, Turn::Straight, Turn::Right, Turn::Back};
    return kTurns[i % 4];
}

static void fillRoute(FakeRoute& route, size_t turnCount, size_t nodeCount) {
    route.clear();
    for (size_t i = 0; i < turnCount; i++) { route.record(turnFromIndex(i)); }
    for (size_t i = 0; i < nodeCount; i++) {
        NodeInfo node;
        node.exits.left = (i % 2) == 0;
        node.exits.straight = (i % 3) == 0;
        node.exits.right = (i % 5) == 0;
        node.exits.finish = false;
        node.exits.type = static_cast<NodeType>(i % 11);
        node.taken = turnFromIndex(i);
        node.visits = static_cast<uint8_t>(i % 3 + 1);
        route.recordNode(node);
    }
}

static void testWifiBackoff() {
    FakeWifiHal hal;
    WifiManager wifi(hal, "net", "secret");
    const uint32_t expected[] = {0, 1000, 3000, 7000, 15000, 31000, 61000, 91000};
    uint32_t times[16] = {};
    size_t found = 0;
    int last = 0;
    for (uint32_t t = 0; t <= 100000; t++) {
        wifi.update(t);
        if (hal.connectCalls != last) {
            if (found < 16) { times[found] = t; }
            found++;
            last = hal.connectCalls;
        }
    }
    CHECK(found == 8);
    for (size_t i = 0; i < 8 && i < found; i++) { CHECK(times[i] == expected[i]); }
    CHECK(hal.credCalls == 1);
    CHECK_STR(hal.ssid_, "net");
    CHECK_STR(hal.password_, "secret");
    CHECK(!wifi.isConnected());
    CHECK(wifi.getRssi() == 0);
}

static void testWifiSuccessAndLoss() {
    FakeWifiHal hal;
    WifiManager wifi(hal, "net", "secret");
    for (uint32_t t = 0; t <= 7000; t++) { wifi.update(t); }
    CHECK(hal.connectCalls == 4);
    hal.connected = true;
    hal.rssi = -48;
    wifi.update(7500);
    CHECK(wifi.isConnected());
    CHECK(wifi.getRssi() == -48);
    for (uint32_t t = 7501; t < 20000; t++) { wifi.update(t); }
    CHECK(hal.connectCalls == 4);
    hal.connected = false;
    wifi.update(20000);
    CHECK(hal.connectCalls == 5);
    CHECK(!wifi.isConnected());
    CHECK(wifi.getRssi() == 0);
    wifi.update(20999);
    CHECK(hal.connectCalls == 5);
    wifi.update(21000);
    CHECK(hal.connectCalls == 6);
    wifi.update(22999);
    CHECK(hal.connectCalls == 6);
    wifi.update(23000);
    CHECK(hal.connectCalls == 7);
    wifi.update(26999);
    CHECK(hal.connectCalls == 7);
    wifi.update(27000);
    CHECK(hal.connectCalls == 8);
    hal.connected = true;
    wifi.update(27500);
    hal.connected = false;
    wifi.update(28000);
    CHECK(hal.connectCalls == 9);
    wifi.update(28999);
    CHECK(hal.connectCalls == 9);
    wifi.update(29000);
    CHECK(hal.connectCalls == 10);
    CHECK(hal.credCalls == 1);
}

static void testWifiWrapAround() {
    FakeWifiHal hal;
    WifiManager wifi(hal, "net", "secret");
    const uint32_t start = 0xFFFFFF00u;
    const uint32_t expected[] = {0, 1000, 3000, 7000};
    uint32_t offsets[8] = {};
    size_t found = 0;
    int last = 0;
    for (uint32_t i = 0; i <= 8000; i++) {
        wifi.update(start + i);
        if (hal.connectCalls != last) {
            if (found < 8) { offsets[found] = i; }
            found++;
            last = hal.connectCalls;
        }
    }
    CHECK(found == 4);
    for (size_t i = 0; i < 4 && i < found; i++) { CHECK(offsets[i] == expected[i]); }
}

static void testLinkUriAndRetry() {
    FakeWifiManager wifi;
    FakeWebSocketHal ws;
    ServerLink link(wifi, ws, cfg::kServerHost, cfg::kServerPort, cfg::kServerPath);
    for (uint32_t t = 0; t <= 5000; t += 100) { link.update(t); }
    CHECK_STR(ws.uri_, "ws://192.168.0.100:8765/robot");
    CHECK(ws.uriCalls == 1);
    CHECK(ws.openCalls == 0);
    CHECK(ws.closeCalls == 0);
    CHECK(!link.isConnected());
    wifi.connected = true;
    link.update(5000);
    CHECK(ws.openCalls == 1);
    link.update(6999);
    CHECK(ws.openCalls == 1);
    link.update(7000);
    CHECK(ws.openCalls == 2);
    link.update(8999);
    CHECK(ws.openCalls == 2);
    link.update(9000);
    CHECK(ws.openCalls == 3);
    CHECK(ws.uriCalls == 1);
    CHECK(!link.isConnected());
    CHECK(!link.takeReconnected());
}

static void testLinkConnectAndHeartbeat() {
    FakeWifiManager wifi;
    FakeWebSocketHal ws;
    ServerLink link(wifi, ws, "10.0.0.5", 80, "/x");
    wifi.connected = true;
    link.update(0);
    CHECK_STR(ws.uri_, "ws://10.0.0.5:80/x");
    ws.open = true;
    link.update(100);
    CHECK(link.isConnected());
    CHECK(link.takeReconnected());
    CHECK(!link.takeReconnected());
    CHECK(ws.sent.count == 1);
    CHECK_STR(ws.sent.text[0], "{\"t\":\"hb\",\"rssi\":-61}");
    link.update(3099);
    CHECK(ws.sent.count == 1);
    wifi.rssi = -70;
    link.update(3100);
    CHECK(ws.sent.count == 2);
    CHECK_STR(ws.sent.text[1], "{\"t\":\"hb\",\"rssi\":-70}");
    link.update(6099);
    CHECK(ws.sent.count == 2);
    link.update(6100);
    CHECK(ws.sent.count == 3);
    CHECK(!link.takeReconnected());
}

static void testLinkReceiveAndSend() {
    FakeWifiManager wifi;
    FakeWebSocketHal ws;
    ServerLink link(wifi, ws, "h", 1, "/p");
    char buf[16];
    CHECK(!link.send("abc", 3));
    ws.inbox.pushText("hello");
    CHECK(!link.receive(buf, sizeof(buf)));
    CHECK(ws.inbox.remaining() == 1);
    wifi.connected = true;
    link.update(0);
    ws.open = true;
    link.update(10);
    CHECK(link.isConnected());
    CHECK(!link.receive(buf, 0));
    CHECK(!link.receive(buf, 1));
    CHECK(ws.inbox.remaining() == 1);
    memset(buf, 'x', sizeof(buf));
    CHECK(link.receive(buf, sizeof(buf)));
    CHECK_STR(buf, "hello");
    CHECK(!link.receive(buf, sizeof(buf)));
    ws.inbox.pushText("hello");
    CHECK(link.receive(buf, 4));
    CHECK_STR(buf, "hel");
    ws.sent.clear();
    CHECK(link.send("abc", 3));
    CHECK_STR(ws.sent.text[0], "abc");
    wifi.connected = false;
    link.update(20);
    CHECK(!link.isConnected());
    CHECK(!link.send("abc", 3));
    CHECK(ws.sent.count == 1);
    ws.inbox.pushText("late");
    CHECK(!link.receive(buf, sizeof(buf)));
}

static void testLinkWifiDropAndReconnect() {
    FakeWifiManager wifi;
    FakeWebSocketHal ws;
    ServerLink link(wifi, ws, "h", 1, "/p");
    wifi.connected = true;
    link.update(0);
    CHECK(ws.openCalls == 1);
    ws.open = true;
    link.update(50);
    CHECK(link.takeReconnected());
    wifi.connected = false;
    link.update(100);
    CHECK(ws.closeCalls == 1);
    CHECK(!ws.open);
    CHECK(!link.isConnected());
    link.update(200);
    CHECK(ws.closeCalls == 1);
    wifi.connected = true;
    link.update(300);
    CHECK(ws.openCalls == 2);
    CHECK(!link.isConnected());
    ws.open = true;
    link.update(400);
    CHECK(link.isConnected());
    CHECK(link.takeReconnected());
    CHECK(!link.takeReconnected());
    ws.open = false;
    link.update(500);
    CHECK(!link.isConnected());
    CHECK(ws.openCalls == 2);
    link.update(2299);
    CHECK(ws.openCalls == 2);
    link.update(2300);
    CHECK(ws.openCalls == 3);
    ws.open = true;
    link.update(2400);
    CHECK(link.isConnected());
    CHECK(link.takeReconnected());
    CHECK(!link.takeReconnected());
}

static void testTelemetryJson() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;

    tele.onState(RobotState::FollowLine, FaultCode::None);
    SensorFrame frame = {};
    frame.count = 5;
    frame.mask = 4;
    frame.activeCount = 1;
    frame.position = -250;
    frame.lineLost = false;
    tele.onFrame(frame);
    NodeInfo node;
    node.exits.left = true;
    node.exits.straight = true;
    node.exits.right = false;
    node.exits.finish = false;
    node.exits.type = NodeType::TJunction;
    node.taken = Turn::Left;
    node.visits = 1;
    tele.onNode(3, node);
    route.record(Turn::Left);
    route.record(Turn::Straight);
    route.record(Turn::Right);
    route.record(Turn::Left);
    tele.onRoute();
    tele.onMessage("calibration ok");
    tele.update(0);
    CHECK(link.sent.count == 5);
    CHECK_STR(link.sent.text[0], "{\"t\":\"state\",\"state\":\"FollowLine\",\"fault\":\"None\"}");
    CHECK_STR(link.sent.text[1], "{\"t\":\"node\",\"i\":3,\"type\":\"TJunction\",\"l\":1,\"s\":1,\"r\":0,\"f\":0,\"taken\":\"L\",\"visits\":1}");
    CHECK_STR(link.sent.text[2], "{\"t\":\"msg\",\"text\":\"calibration ok\"}");
    CHECK(startsWith(link.sent.text[3], "{\"t\":\"frame\""));
    CHECK_STR(link.sent.text[4], "{\"t\":\"route\",\"from\":0,\"turns\":\"LSRL\"}");
}

static void testTelemetryJsonOrderAndNames() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    SensorFrame frame = {};
    frame.mask = 4;
    frame.position = -250;
    frame.lineLost = false;
    tele.onFrame(frame);
    tele.update(0);
    CHECK(link.sent.count == 1);
    CHECK_STR(link.sent.text[0], "{\"t\":\"frame\",\"mask\":4,\"pos\":-250,\"lost\":0}");
    frame.mask = 0;
    frame.position = 1000;
    frame.lineLost = true;
    tele.onFrame(frame);
    tele.update(100);
    CHECK_STR(link.sent.text[1], "{\"t\":\"frame\",\"mask\":0,\"pos\":1000,\"lost\":1}");
    link.sent.clear();
    tele.onState(RobotState::Fault, FaultCode::RouteOverflow);
    tele.onState(RobotState::Calibrating, FaultCode::CalibrationFailed);
    NodeInfo node;
    node.exits.left = false;
    node.exits.straight = false;
    node.exits.right = true;
    node.exits.finish = true;
    node.exits.type = NodeType::Ambiguous;
    node.taken = Turn::Back;
    node.visits = 2;
    tele.onNode(12, node);
    tele.update(200);
    CHECK_STR(link.sent.text[0], "{\"t\":\"state\",\"state\":\"Fault\",\"fault\":\"RouteOverflow\"}");
    CHECK_STR(link.sent.text[1], "{\"t\":\"state\",\"state\":\"Calibrating\",\"fault\":\"CalibrationFailed\"}");
    CHECK_STR(link.sent.text[2], "{\"t\":\"node\",\"i\":12,\"type\":\"Ambiguous\",\"l\":0,\"s\":0,\"r\":1,\"f\":1,\"taken\":\"B\",\"visits\":2}");
    link.sent.clear();
    tele.onRoute();
    tele.update(300);
    CHECK(link.sent.count == 1);
    CHECK_STR(link.sent.text[0], "{\"t\":\"route\",\"from\":0,\"turns\":\"\"}");
}

static void testTelemetryMessageEscaping() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    tele.onMessage("a\"b\\c\nd\te\rf\x01");
    tele.onMessage("");
    tele.onMessage(nullptr);
    char longText[400];
    memset(longText, 'x', sizeof(longText) - 1);
    longText[sizeof(longText) - 1] = '\0';
    tele.onMessage(longText);
    char quotes[300];
    memset(quotes, '"', sizeof(quotes) - 1);
    quotes[sizeof(quotes) - 1] = '\0';
    tele.onMessage(quotes);
    tele.update(0);
    CHECK(link.sent.count == 5);
    CHECK_STR(link.sent.text[0], "{\"t\":\"msg\",\"text\":\"a\\\"b\\\\c\\nd\\te\\rf\\u0001\"}");
    CHECK_STR(link.sent.text[1], "{\"t\":\"msg\",\"text\":\"\"}");
    CHECK_STR(link.sent.text[2], "{\"t\":\"msg\",\"text\":\"\"}");
    CHECK(link.sent.len[3] == 255);
    CHECK(startsWith(link.sent.text[3], "{\"t\":\"msg\",\"text\":\"xxx"));
    CHECK(link.sent.text[3][253] == '"' && link.sent.text[3][254] == '}');
    CHECK(link.sent.len[4] <= 255);
    const size_t n = link.sent.len[4];
    CHECK(link.sent.text[4][n - 1] == '}' && link.sent.text[4][n - 2] == '"');
    CHECK(link.sent.text[4][n - 3] == '"' && link.sent.text[4][n - 4] == '\\');
}

static void testTelemetryFrameThrottle() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, cfg::kTelemetryHz);
    link.connected = true;
    SensorFrame frame = {};
    for (uint32_t t = 0; t < 1000; t += 10) {
        tele.onFrame(frame);
        tele.update(t);
    }
    CHECK(link.sent.count == 10);
    for (size_t i = 0; i < link.sent.count; i++) { CHECK(startsWith(link.sent.text[i], "{\"t\":\"frame\"")); }
    CHECK(tele.droppedCount() == 0);

    FakeServerLink link2;
    RemoteTelemetry tele2(link2, route, 0);
    link2.connected = true;
    for (uint32_t t = 0; t < 1000; t += 10) {
        tele2.onFrame(frame);
        tele2.update(t);
    }
    CHECK(link2.sent.count == 0);
}

static void testTelemetryFramesDroppedWhenDown() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    SensorFrame frame = {};
    for (uint32_t t = 0; t < 2000; t += 10) {
        tele.onFrame(frame);
        tele.update(t);
    }
    CHECK(link.sent.count == 0);
    CHECK(tele.droppedCount() == 0);
    link.connected = true;
    tele.update(2000);
    tele.update(2200);
    CHECK(link.sent.count == 0);
    tele.onFrame(frame);
    tele.update(2300);
    CHECK(link.sent.count == 1);
}

static void testTelemetryQueueOverflow() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    char text[16];
    for (int i = 0; i < 20; i++) {
        snprintf(text, sizeof(text), "m%d", i);
        tele.onMessage(text);
    }
    tele.update(0);
    CHECK(tele.droppedCount() == 4);
    CHECK(link.sent.count == 0);
    link.connected = true;
    tele.update(10);
    CHECK(link.sent.count == 8);
    tele.update(20);
    CHECK(link.sent.count == 16);
    tele.update(30);
    CHECK(link.sent.count == 16);
    for (size_t i = 0; i < 16; i++) {
        char expected[64];
        snprintf(expected, sizeof(expected), "{\"t\":\"msg\",\"text\":\"m%u\"}", static_cast<unsigned>(i));
        CHECK_STR(link.sent.text[i], expected);
    }
    CHECK(tele.droppedCount() == 4);
}

static void testTelemetrySendFailureKeepsMessage() {
    FakeServerLink link;
    FakeRoute route;
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    link.sendCapacity = 0;
    tele.onMessage("a");
    tele.onMessage("b");
    tele.update(0);
    tele.update(10);
    CHECK(link.sent.count == 0);
    CHECK(tele.droppedCount() == 0);
    link.sendCapacity = 1;
    tele.update(20);
    CHECK(link.sent.count == 1);
    CHECK_STR(link.sent.text[0], "{\"t\":\"msg\",\"text\":\"a\"}");
    tele.update(30);
    CHECK(link.sent.count == 1);
    link.sendCapacity = 10;
    tele.update(40);
    CHECK(link.sent.count == 2);
    CHECK_STR(link.sent.text[1], "{\"t\":\"msg\",\"text\":\"b\"}");
    tele.update(50);
    CHECK(link.sent.count == 2);
}

static void testTelemetryRouteChunking() {
    FakeServerLink link;
    FakeRoute route;
    fillRoute(route, 300, 0);
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    tele.onRoute();
    tele.update(0);
    CHECK(link.sent.count == 3);
    const char* prefix[3] = {"{\"t\":\"route\",\"from\":0,\"turns\":\"", "{\"t\":\"route\",\"from\":128,\"turns\":\"",
                             "{\"t\":\"route\",\"from\":256,\"turns\":\""};
    const size_t chunk[3] = {128, 128, 44};
    const size_t first[3] = {0, 128, 256};
    for (size_t c = 0; c < 3 && c < link.sent.count; c++) {
        CHECK(startsWith(link.sent.text[c], prefix[c]));
        const size_t start = strlen(prefix[c]);
        CHECK(link.sent.len[c] == start + chunk[c] + 2);
        for (size_t i = 0; i < chunk[c]; i++) {
            CHECK(link.sent.text[c][start + i] == static_cast<char>(turnFromIndex(first[c] + i)));
        }
        CHECK(link.sent.text[c][link.sent.len[c] - 1] == '}');
    }
    tele.update(10);
    CHECK(link.sent.count == 3);
    fillRoute(route, 128, 0);
    tele.onRoute();
    tele.update(20);
    CHECK(link.sent.count == 4);
    CHECK(startsWith(link.sent.text[3], "{\"t\":\"route\",\"from\":0,"));
    tele.update(30);
    CHECK(link.sent.count == 4);
}

static void testTelemetryResync() {
    FakeServerLink link;
    FakeRoute route;
    fillRoute(route, 300, 40);
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    tele.onState(RobotState::Manual, FaultCode::None);
    tele.update(0);
    CHECK(link.sent.count == 1);
    link.sent.clear();

    link.reconnected = true;
    tele.update(100);
    CHECK(link.sent.count == 8);
    for (uint32_t t = 110; t < 200; t += 10) { tele.update(t); }
    CHECK(link.sent.count == 44);
    CHECK_STR(link.sent.text[0], "{\"t\":\"state\",\"state\":\"Manual\",\"fault\":\"None\"}");
    for (size_t i = 0; i < 40; i++) {
        char prefix[40];
        snprintf(prefix, sizeof(prefix), "{\"t\":\"node\",\"i\":%u,", static_cast<unsigned>(i));
        CHECK(startsWith(link.sent.text[1 + i], prefix));
    }
    CHECK(startsWith(link.sent.text[41], "{\"t\":\"route\",\"from\":0,"));
    CHECK(startsWith(link.sent.text[42], "{\"t\":\"route\",\"from\":128,"));
    CHECK(startsWith(link.sent.text[43], "{\"t\":\"route\",\"from\":256,"));
    CHECK(tele.droppedCount() == 0);

    link.sent.clear();
    link.reconnected = true;
    for (uint32_t t = 200; t < 400; t += 10) { tele.update(t); }
    CHECK(link.sent.count == 44);
    CHECK(tele.droppedCount() == 0);
}

static void testTelemetryResyncWithoutState() {
    FakeServerLink link;
    FakeRoute route;
    fillRoute(route, 0, 2);
    RemoteTelemetry tele(link, route, 10);
    link.connected = true;
    link.reconnected = true;
    tele.update(0);
    CHECK(link.sent.count == 3);
    CHECK(startsWith(link.sent.text[0], "{\"t\":\"node\",\"i\":0,"));
    CHECK(startsWith(link.sent.text[1], "{\"t\":\"node\",\"i\":1,"));
    CHECK_STR(link.sent.text[2], "{\"t\":\"route\",\"from\":0,\"turns\":\"\"}");
}

static bool runText(const char* text, RemoteCommand& out) {
    FakeServerLink link;
    RemoteControl control(link);
    link.inbox.pushText(text);
    control.update(0);
    return control.poll(out);
}

static void expectType(const char* text, RemoteCommandType type) {
    RemoteCommand out = {};
    const bool ok = runText(text, out);
    if (!ok || out.type != type) {
        printf("control: unexpected result for [%s]\n", text);
        g_failures++;
        return;
    }
    if (type != RemoteCommandType::Drive) {
        CHECK(out.left == 0.0f);
        CHECK(out.right == 0.0f);
    }
}

static void expectIgnored(const char* text) {
    RemoteCommand out = {};
    if (runText(text, out)) {
        printf("control: [%s] should be ignored\n", text);
        g_failures++;
    }
}

static void expectDrive(const char* text, float left, float right) {
    RemoteCommand out = {};
    if (!runText(text, out) || out.type != RemoteCommandType::Drive || out.left != left || out.right != right) {
        printf("control: bad drive result for [%s]\n", text);
        g_failures++;
    }
}

static void testControlCommands() {
    expectType("{\"cmd\":\"explore\"}", RemoteCommandType::Explore);
    expectType("{\"cmd\":\"replay\"}", RemoteCommandType::Replay);
    expectType("{\"cmd\":\"stop\"}", RemoteCommandType::Stop);
    expectType("{\"cmd\":\"manual\"}", RemoteCommandType::Manual);
    expectType("{\"cmd\":\"map\"}", RemoteCommandType::RequestMap);
    expectType("{\"cmd\":\"stop\",\"left\":50,\"right\":10}", RemoteCommandType::Stop);
    expectDrive("{\"cmd\":\"drive\",\"left\":50,\"right\":-20}", 50.0f, -20.0f);
    expectDrive("{\"cmd\":\"drive\",\"left\":250,\"right\":-300}", 100.0f, -100.0f);
    expectDrive("{\"cmd\":\"drive\",\"left\":-250,\"right\":300}", -100.0f, 100.0f);
    expectDrive("{\"cmd\":\"drive\",\"left\":12.5,\"right\":-0.5e1}", 12.5f, -5.0f);
    expectDrive("{\"right\":5,\"cmd\":\"drive\",\"left\":-5}", -5.0f, 5.0f);
    expectDrive("{\"cmd\":\"drive\",\"left\":0,\"right\":0}", 0.0f, 0.0f);
}

static void testControlIgnored() {
    expectIgnored("");
    expectIgnored("{");
    expectIgnored("}");
    expectIgnored("{}");
    expectIgnored("{\"cmd\":}");
    expectIgnored("{\"cmd\":\"explore\"");
    expectIgnored("{\"cmd\":\"explore\"}x");
    expectIgnored("{\"cmd\":\"explore\"}{}");
    expectIgnored("[1]");
    expectIgnored("{\"cmd\":{\"a\":1}}");
    expectIgnored("{\"cmd\":\"fly\"}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":\"a\",\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":null,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1e999,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1,\"right\":-1e999}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1234567890123456789012345678901234567890,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":nan,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":-,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1.,\"right\":1}");
    expectIgnored("{\"cmd\":\"drive\",\"left\":1e,\"right\":1}");
    expectIgnored("{\"cmd\":\"explore\",}");
    expectIgnored("{\"cmd\":\"explore\",\"x\":[1]}");
    expectIgnored("{\"cmd\":\"explore\",\"x\":{}}");
    expectIgnored("{\"cmd\":[1]}");
    expectIgnored("{\"cmd\":1}");
    expectIgnored("{\"cmd\":true}");
    expectIgnored("{\"cmd\" \"explore\"}");
    expectIgnored("{cmd:\"explore\"}");
    expectIgnored("{\"cmd\":\"expl\\ore\"}");
    expectIgnored("{\"cmd\":\"expl\\u00zz\"}");
    expectIgnored("{\"cmd\":\"expl\\u00");
    expectIgnored("{\"cmd\":\"explore\\");
    expectIgnored("{\"cmd\":\"explorexxxxxxxxxxxxxxxxxx\"}");
    expectIgnored("{\"cmd\":\"expl\\u006fre\"}");
    expectIgnored("{\"cmd\":\"ex\nplore\"}");
    expectIgnored("{\"cmd\":\"explore\",\"x\":tru}");
    expectIgnored("{\"cmd\":\"explore\",\"x\":truex}");
    expectIgnored("{\"cmd\":\"explore\" \"x\":1}");
    expectIgnored("{\"cmd\":\"explore\",,\"x\":1}");
    expectIgnored("{\"cmd\":\"explore\"}\x01");
    expectIgnored("{\"x\":\"explore\"}");
    expectIgnored("{\"CMD\":\"explore\"}");
    expectIgnored("{\"cmd\":\"Explore\"}");
    expectIgnored("{\"cmd\":\"stop\",\"cmd\":\"fly\"}");
    expectIgnored("{\"cmd\":\"stop\",\"cmd\":5}");
}

static void testControlAccepted() {
    expectType("  {  \"cmd\"  :  \"explore\"  }  ", RemoteCommandType::Explore);
    expectType("\t\r\n{\n\"cmd\"\t:\r\"stop\"\n}\n", RemoteCommandType::Stop);
    expectType("{\"x\":\"\\u00e9\\u0041\\n\\t\\r\\b\\f\\/\\\"\\\\\",\"cmd\":\"stop\"}", RemoteCommandType::Stop);
    expectType("{\"a\":true,\"b\":false,\"c\":null,\"d\":-1.5e+3,\"e\":0.25E-2,\"cmd\":\"map\"}", RemoteCommandType::RequestMap);
    expectType("{\"name\":\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\",\"cmd\":\"replay\"}", RemoteCommandType::Replay);
    expectType("{\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\":1,\"cmd\":\"manual\"}", RemoteCommandType::Manual);
    expectType("{\"cmd\":\"stop\",\"cmd\":\"explore\"}", RemoteCommandType::Explore);
    expectType("{\"cmd\":5,\"cmd\":\"replay\"}", RemoteCommandType::Replay);
    expectType("{\"c\\u006dd\":\"stop\",\"cmd\":\"manual\"}", RemoteCommandType::Manual);
    expectType("{\"cmd\":\"stop\",\"t\":\"hb\",\"rssi\":-61}", RemoteCommandType::Stop);
}

static void testControlRing() {
    FakeServerLink link;
    RemoteControl control(link);
    char text[64];
    for (int i = 1; i <= 12; i++) {
        snprintf(text, sizeof(text), "{\"cmd\":\"drive\",\"left\":%d,\"right\":0}", i);
        link.inbox.pushText(text);
    }
    control.update(0);
    CHECK(link.inbox.remaining() == 4);
    control.update(10);
    CHECK(link.inbox.remaining() == 0);
    RemoteCommand out = {};
    for (int i = 1; i <= 8; i++) {
        CHECK(control.poll(out));
        CHECK(out.type == RemoteCommandType::Drive);
        CHECK(out.left == static_cast<float>(i));
    }
    CHECK(!control.poll(out));
    link.inbox.pushText("{\"cmd\":\"stop\"}");
    control.update(20);
    CHECK(control.poll(out));
    CHECK(out.type == RemoteCommandType::Stop);
    CHECK(!control.poll(out));
}

static uint32_t g_seed = 12345u;

static uint32_t nextRandom() {
    g_seed = g_seed * 1664525u + 1013904223u;
    return g_seed >> 8;
}

static void testControlFuzz() {
    static const char* const kSamples[] = {
        "{\"cmd\":\"explore\"}",
        "{\"cmd\":\"replay\"}",
        "{\"cmd\":\"stop\"}",
        "{\"cmd\":\"manual\"}",
        "{\"cmd\":\"map\"}",
        "{\"cmd\":\"drive\",\"left\":50,\"right\":-20}",
        "{\"cmd\":\"drive\",\"left\":250.5e0,\"right\":-3e2,\"x\":\"\\u00e9\\n\"}",
        " { \"a\" : [1] , \"cmd\" : \"drive\" , \"left\" : 1e999 } ",
        "{\"t\":true,\"u\":null,\"cmd\":\"stop\",\"v\":-0.5}",
    };
    const size_t sampleCount = sizeof(kSamples) / sizeof(kSamples[0]);
    FakeServerLink link;
    RemoteControl control(link);
    size_t accepted = 0;
    for (int iteration = 0; iteration < 20000; iteration++) {
        char data[kMessageSize];
        size_t len = 0;
        if (nextRandom() % 2 == 0) {
            len = nextRandom() % 256;
            for (size_t i = 0; i < len; i++) { data[i] = static_cast<char>(nextRandom() & 0xFF); }
        } else {
            const char* sample = kSamples[nextRandom() % sampleCount];
            len = strlen(sample);
            memcpy(data, sample, len);
            const uint32_t mutations = nextRandom() % 4;
            for (uint32_t m = 0; m < mutations; m++) {
                const uint32_t kind = nextRandom() % 4;
                if (len == 0) { break; }
                const size_t at = nextRandom() % len;
                if (kind == 0) {
                    data[at] = static_cast<char>(nextRandom() & 0xFF);
                } else if (kind == 1) {
                    for (size_t i = at; i + 1 < len; i++) { data[i] = data[i + 1]; }
                    len--;
                } else if (kind == 2 && len + 1 < kMessageSize) {
                    for (size_t i = len; i > at; i--) { data[i] = data[i - 1]; }
                    data[at] = static_cast<char>(nextRandom() & 0xFF);
                    len++;
                } else {
                    len = at;
                }
            }
        }
        link.inbox.clear();
        link.inbox.push(data, len);
        control.update(static_cast<uint32_t>(iteration));
        RemoteCommand out = {};
        while (control.poll(out)) {
            accepted++;
            CHECK(out.type != RemoteCommandType::None);
            CHECK(out.left >= -100.0f && out.left <= 100.0f);
            CHECK(out.right >= -100.0f && out.right <= 100.0f);
            if (out.type != RemoteCommandType::Drive) {
                CHECK(out.left == 0.0f && out.right == 0.0f);
            }
        }
    }
    CHECK(accepted > 1000);
    printf("fuzz: %u accepted of 20000\n", static_cast<unsigned>(accepted));
}

int main() {
    testWifiBackoff();
    testWifiSuccessAndLoss();
    testWifiWrapAround();
    testLinkUriAndRetry();
    testLinkConnectAndHeartbeat();
    testLinkReceiveAndSend();
    testLinkWifiDropAndReconnect();
    testTelemetryJson();
    testTelemetryJsonOrderAndNames();
    testTelemetryMessageEscaping();
    testTelemetryFrameThrottle();
    testTelemetryFramesDroppedWhenDown();
    testTelemetryQueueOverflow();
    testTelemetrySendFailureKeepsMessage();
    testTelemetryRouteChunking();
    testTelemetryResync();
    testTelemetryResyncWithoutState();
    testControlCommands();
    testControlIgnored();
    testControlAccepted();
    testControlRing();
    testControlFuzz();
    if (g_failures != 0) {
        printf("%d check(s) failed\n", g_failures);
        return 1;
    }
    printf("ALL OK\n");
    return 0;
}
