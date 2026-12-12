#include "include/RemoteControl.h"
#include <stdlib.h>
#include <string.h>

namespace lf {

namespace {

constexpr size_t kTokenMax = 15;
constexpr size_t kNumberMax = 31;

enum class ValueKind : uint8_t { None, String, Number, Literal };

class Parser {
 public:
    explicit Parser(const char* text) : text_(text), pos_(0), hasCmd_(false), hasLeft_(false),
                                        hasRight_(false), left_(0.0), right_(0.0) {
        cmd_[0] = '\0';
    }

    bool parseObject() {
        skipSpace();
        if (!accept('{')) { return false; }
        skipSpace();
        if (accept('}')) { return finish(); }
        for (;;) {
            char key[kTokenMax + 1];
            bool keyTooLong = false;
            if (!parseString(key, keyTooLong)) { return false; }
            skipSpace();
            if (!accept(':')) { return false; }
            skipSpace();
            if (!parseValue(keyTooLong ? "" : key)) { return false; }
            skipSpace();
            if (accept(',')) {
                skipSpace();
                continue;
            }
            if (accept('}')) { return finish(); }
            return false;
        }
    }

    bool hasCmd() const { return hasCmd_; }
    const char* cmd() const { return cmd_; }
    bool hasLeft() const { return hasLeft_; }
    bool hasRight() const { return hasRight_; }
    double left() const { return left_; }
    double right() const { return right_; }

 private:
    char peek() const { return text_[pos_]; }

    bool accept(char c) {
        if (text_[pos_] != c || c == '\0') { return false; }
        pos_++;
        return true;
    }

    void skipSpace() {
        while (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' || text_[pos_] == '\r') { pos_++; }
    }

    bool finish() {
        skipSpace();
        return peek() == '\0';
    }

    static bool isDigit(char c) { return c >= '0' && c <= '9'; }

    static bool isHex(char c) {
        return isDigit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    }

    bool parseString(char* out, bool& tooLong) {
        tooLong = false;
        if (!accept('"')) { return false; }
        size_t len = 0;
        for (;;) {
            const char c = peek();
            if (c == '\0') { return false; }
            if (static_cast<unsigned char>(c) < 0x20) { return false; }
            pos_++;
            if (c == '"') { break; }
            char decoded = c;
            if (c == '\\') {
                const char e = peek();
                if (e == '\0') { return false; }
                pos_++;
                if (e == 'n') {
                    decoded = '\n';
                } else if (e == 't') {
                    decoded = '\t';
                } else if (e == 'r') {
                    decoded = '\r';
                } else if (e == 'b') {
                    decoded = '\b';
                } else if (e == 'f') {
                    decoded = '\f';
                } else if (e == '"' || e == '\\' || e == '/') {
                    decoded = e;
                } else if (e == 'u') {
                    for (int i = 0; i < 4; i++) {
                        if (!isHex(peek())) { return false; }
                        pos_++;
                    }
                    decoded = '?';
                } else {
                    return false;
                }
            }
            if (len < kTokenMax) {
                out[len++] = decoded;
            } else {
                tooLong = true;
            }
        }
        out[len] = '\0';
        return true;
    }

    bool parseNumber(double& value, bool& valid) {
        char token[kNumberMax + 1];
        size_t len = 0;
        bool overflow = false;
        const size_t start = pos_;
        if (peek() == '-') { pos_++; }
        if (!isDigit(peek())) { return false; }
        while (isDigit(peek())) { pos_++; }
        if (peek() == '.') {
            pos_++;
            if (!isDigit(peek())) { return false; }
            while (isDigit(peek())) { pos_++; }
        }
        if (peek() == 'e' || peek() == 'E') {
            pos_++;
            if (peek() == '+' || peek() == '-') { pos_++; }
            if (!isDigit(peek())) { return false; }
            while (isDigit(peek())) { pos_++; }
        }
        for (size_t i = start; i < pos_; i++) {
            if (len < kNumberMax) {
                token[len++] = text_[i];
            } else {
                overflow = true;
            }
        }
        token[len] = '\0';
        valid = false;
        value = 0.0;
        if (!overflow) {
            const double parsed = strtod(token, nullptr);
            if (parsed - parsed == 0.0) {
                value = parsed;
                valid = true;
            }
        }
        return true;
    }

    bool parseLiteral() {
        if (strncmp(text_ + pos_, "true", 4) == 0) {
            pos_ += 4;
            return true;
        }
        if (strncmp(text_ + pos_, "false", 5) == 0) {
            pos_ += 5;
            return true;
        }
        if (strncmp(text_ + pos_, "null", 4) == 0) {
            pos_ += 4;
            return true;
        }
        return false;
    }

    bool parseValue(const char* key) {
        const char c = peek();
        const bool isCmd = strcmp(key, "cmd") == 0;
        const bool isLeft = strcmp(key, "left") == 0;
        const bool isRight = strcmp(key, "right") == 0;
        if (c == '"') {
            char value[kTokenMax + 1];
            bool tooLong = false;
            if (!parseString(value, tooLong)) { return false; }
            if (isCmd) {
                hasCmd_ = !tooLong;
                strcpy(cmd_, value);
            }
            if (isLeft) { hasLeft_ = false; }
            if (isRight) { hasRight_ = false; }
            return true;
        }
        if (c == '-' || isDigit(c)) {
            double value = 0.0;
            bool valid = false;
            if (!parseNumber(value, valid)) { return false; }
            if (isCmd) { hasCmd_ = false; }
            if (isLeft) {
                hasLeft_ = valid;
                left_ = value;
            }
            if (isRight) {
                hasRight_ = valid;
                right_ = value;
            }
            return true;
        }
        if (!parseLiteral()) { return false; }
        if (isCmd) { hasCmd_ = false; }
        if (isLeft) { hasLeft_ = false; }
        if (isRight) { hasRight_ = false; }
        return true;
    }

    const char* text_;
    size_t pos_;
    bool hasCmd_;
    bool hasLeft_;
    bool hasRight_;
    double left_;
    double right_;
    char cmd_[kTokenMax + 1];
};

float clampPercent(double value) {
    if (value > 100.0) { return 100.0f; }
    if (value < -100.0) { return -100.0f; }
    return static_cast<float>(value);
}

}  // namespace

RemoteControl::RemoteControl(IServerLink& link) : link_(link), head_(0), count_(0) {
    memset(queue_, 0, sizeof(queue_));
}

bool RemoteControl::parse(const char* text, RemoteCommand& out) {
    Parser parser(text);
    if (!parser.parseObject() || !parser.hasCmd()) { return false; }
    const char* cmd = parser.cmd();
    out.left = 0.0f;
    out.right = 0.0f;
    if (strcmp(cmd, "explore") == 0) {
        out.type = RemoteCommandType::Explore;
    } else if (strcmp(cmd, "replay") == 0) {
        out.type = RemoteCommandType::Replay;
    } else if (strcmp(cmd, "stop") == 0) {
        out.type = RemoteCommandType::Stop;
    } else if (strcmp(cmd, "manual") == 0) {
        out.type = RemoteCommandType::Manual;
    } else if (strcmp(cmd, "map") == 0) {
        out.type = RemoteCommandType::RequestMap;
    } else if (strcmp(cmd, "drive") == 0) {
        if (!parser.hasLeft() || !parser.hasRight()) { return false; }
        out.type = RemoteCommandType::Drive;
        out.left = clampPercent(parser.left());
        out.right = clampPercent(parser.right());
    } else {
        return false;
    }
    return true;
}

void RemoteControl::push(const RemoteCommand& command) {
    if (count_ >= kQueueSize) { return; }
    queue_[(head_ + count_) % kQueueSize] = command;
    count_++;
}

void RemoteControl::update(uint32_t nowMs) {
    (void)nowMs;
    char buf[kMessageSize];
    for (size_t i = 0; i < kMaxReadPerUpdate; i++) {
        if (!link_.receive(buf, sizeof(buf))) { break; }
        RemoteCommand command;
        if (parse(buf, command)) { push(command); }
    }
}

bool RemoteControl::poll(RemoteCommand& out) {
    if (count_ == 0) { return false; }
    out = queue_[head_];
    head_ = (head_ + 1) % kQueueSize;
    count_--;
    return true;
}

}  // namespace lf
