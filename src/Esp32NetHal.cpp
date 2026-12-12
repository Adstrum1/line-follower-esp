#include "hal/Esp32NetHal.h"

#include <string.h>
#include <stdlib.h>
#include "esp_wifi.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_transport_tcp.h"
#include "esp_transport_ws.h"

namespace lf {

namespace {

const int kOutDepth = 16;
const int kInDepth = 8;
const int kMaxMessage = 255;
const int kConnectTimeoutMs = 3000;
const int kSendTimeoutMs = 200;
const int kReadTimeoutMs = 20;
const int kBodyTimeoutMs = 100;

bool parseUri(const char* uri, char* host, size_t hostSize, int* port, char* path, size_t pathSize) {
    const char prefix[] = "ws://";
    if (strncmp(uri, prefix, sizeof(prefix) - 1) != 0) {
        return false;
    }
    const char* p = uri + sizeof(prefix) - 1;
    size_t hostLen = 0;
    while (p[hostLen] != '\0' && p[hostLen] != ':' && p[hostLen] != '/') {
        hostLen++;
    }
    if (hostLen == 0 || hostLen >= hostSize) {
        return false;
    }
    memcpy(host, p, hostLen);
    host[hostLen] = '\0';
    p += hostLen;
    *port = 80;
    if (*p == ':') {
        p++;
        int value = 0;
        int digits = 0;
        while (*p >= '0' && *p <= '9') {
            value = value * 10 + (*p - '0');
            digits++;
            p++;
            if (value > 65535) {
                return false;
            }
        }
        if (digits == 0 || value == 0) {
            return false;
        }
        *port = value;
    }
    if (*p == '\0') {
        strcpy(path, "/");
    } else {
        if (strlen(p) >= pathSize) {
            return false;
        }
        strcpy(path, p);
    }
    return true;
}

}  // namespace

void Esp32NetHal::begin() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(esp_netif_init());
    err = esp_event_loop_create_default();
    if (err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &Esp32NetHal::onEvent, this));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &Esp32NetHal::onEvent, this));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    outQueue_ = xQueueCreate(kOutDepth, sizeof(NetMessage));
    inQueue_ = xQueueCreate(kInDepth, sizeof(NetMessage));
    xTaskCreate(&Esp32NetHal::taskEntry, "net_socket", 6144, this, 5, nullptr);
}

void Esp32NetHal::onEvent(void* arg, esp_event_base_t base, int32_t id, void* data) {
    Esp32NetHal* self = static_cast<Esp32NetHal*>(arg);
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        self->connected_ = false;
        self->connecting_ = false;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        self->connected_ = true;
        self->connecting_ = false;
    }
}

void Esp32NetHal::setCredentials(const char* ssid, const char* password) {
    wifi_config_t config;
    memset(&config, 0, sizeof(config));
    strncpy(reinterpret_cast<char*>(config.sta.ssid), ssid, sizeof(config.sta.ssid));
    strncpy(reinterpret_cast<char*>(config.sta.password), password, sizeof(config.sta.password) - 1);
    config.sta.threshold.authmode = (password[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA_PSK;
    esp_wifi_set_config(WIFI_IF_STA, &config);
}

void Esp32NetHal::setConnectEnabled(bool enabled) {
    if (enabled) {
        if (!connected_ && !connecting_) {
            connecting_ = true;
            if (esp_wifi_connect() != ESP_OK) {
                connecting_ = false;
            }
        }
    } else {
        connecting_ = false;
        esp_wifi_disconnect();
    }
}

bool Esp32NetHal::getConnected() const {
    return connected_;
}

int8_t Esp32NetHal::getRssi() const {
    if (!connected_) {
        return 0;
    }
    wifi_ap_record_t info;
    if (esp_wifi_sta_get_ap_info(&info) != ESP_OK) {
        return 0;
    }
    return info.rssi;
}

void Esp32NetHal::setUri(const char* uri) {
    portENTER_CRITICAL(&lock_);
    strncpy(uri_, uri, sizeof(uri_) - 1);
    uri_[sizeof(uri_) - 1] = '\0';
    portEXIT_CRITICAL(&lock_);
}

void Esp32NetHal::setOpenEnabled(bool enabled) {
    if (enabled) {
        if (!open_ && !opening_) {
            openRequest_ = true;
        }
    } else {
        openRequest_ = false;
        closeRequest_ = true;
    }
}

bool Esp32NetHal::getOpen() const {
    return open_;
}

bool Esp32NetHal::send(const char* data, size_t len) {
    if (!open_ || len > kMaxMessage || outQueue_ == nullptr) {
        return false;
    }
    NetMessage message;
    message.len = static_cast<uint16_t>(len);
    memcpy(message.data, data, len);
    return xQueueSend(outQueue_, &message, 0) == pdTRUE;
}

size_t Esp32NetHal::receive(char* buf, size_t maxLen) {
    if (inQueue_ == nullptr) {
        return 0;
    }
    NetMessage message;
    if (xQueueReceive(inQueue_, &message, 0) != pdTRUE) {
        return 0;
    }
    size_t count = message.len < maxLen ? message.len : maxLen;
    memcpy(buf, message.data, count);
    return count;
}

void Esp32NetHal::taskEntry(void* arg) {
    static_cast<Esp32NetHal*>(arg)->taskLoop();
}

void Esp32NetHal::taskLoop() {
    while (true) {
        if (!open_) {
            closeRequest_ = false;
            if (openRequest_.exchange(false) && connected_) {
                opening_ = true;
                if (openSocket()) {
                    open_ = true;
                }
                opening_ = false;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        } else {
            openRequest_ = false;
            if (closeRequest_.exchange(false) || !connected_) {
                closeSocket();
            } else if (!sendPending() || !readSocket()) {
                closeSocket();
            }
        }
    }
}

bool Esp32NetHal::openSocket() {
    char uri[sizeof(uri_)];
    portENTER_CRITICAL(&lock_);
    memcpy(uri, uri_, sizeof(uri));
    portEXIT_CRITICAL(&lock_);

    char host[64];
    char path[96];
    int port = 80;
    if (!parseUri(uri, host, sizeof(host), &port, path, sizeof(path))) {
        return false;
    }

    tcp_ = esp_transport_tcp_init();
    if (tcp_ == nullptr) {
        return false;
    }
    ws_ = esp_transport_ws_init(tcp_);
    if (ws_ == nullptr) {
        esp_transport_destroy(tcp_);
        tcp_ = nullptr;
        return false;
    }
    esp_transport_ws_set_path(ws_, path);
    if (esp_transport_connect(ws_, host, port, kConnectTimeoutMs) != 0) {
        esp_transport_close(ws_);
        esp_transport_destroy(ws_);
        esp_transport_destroy(tcp_);
        ws_ = nullptr;
        tcp_ = nullptr;
        return false;
    }
    return true;
}

void Esp32NetHal::closeSocket() {
    if (ws_ != nullptr) {
        if (connected_) {
            esp_transport_ws_send_raw(ws_, static_cast<ws_transport_opcodes_t>(WS_TRANSPORT_OPCODES_CLOSE | WS_TRANSPORT_OPCODES_FIN),
                                      nullptr, 0, kSendTimeoutMs);
        }
        esp_transport_close(ws_);
        esp_transport_destroy(ws_);
        ws_ = nullptr;
    }
    if (tcp_ != nullptr) {
        esp_transport_destroy(tcp_);
        tcp_ = nullptr;
    }
    open_ = false;
    clearOutgoing();
}

void Esp32NetHal::clearOutgoing() {
    NetMessage message;
    while (xQueueReceive(outQueue_, &message, 0) == pdTRUE) {
    }
}

bool Esp32NetHal::sendPending() {
    NetMessage message;
    while (xQueueReceive(outQueue_, &message, 0) == pdTRUE) {
        int sent = esp_transport_ws_send_raw(ws_, static_cast<ws_transport_opcodes_t>(WS_TRANSPORT_OPCODES_TEXT | WS_TRANSPORT_OPCODES_FIN),
                                             message.data, message.len, kSendTimeoutMs);
        if (sent < 0) {
            return false;
        }
    }
    return true;
}

bool Esp32NetHal::readSocket() {
    NetMessage message;
    int got = esp_transport_read(ws_, message.data, sizeof(message.data), kReadTimeoutMs);
    if (got < 0) {
        return false;
    }
    if (got == 0) {
        return true;
    }

    ws_transport_opcodes_t opcode = esp_transport_ws_get_read_opcode(ws_);
    int payload = esp_transport_ws_get_read_payload_len(ws_);
    bool fits = payload <= kMaxMessage;
    char skip[64];
    int total = got;
    while (total < payload) {
        int part;
        if (fits) {
            part = esp_transport_read(ws_, message.data + total, payload - total, kBodyTimeoutMs);
        } else {
            part = esp_transport_read(ws_, skip, sizeof(skip), kBodyTimeoutMs);
        }
        if (part <= 0) {
            return false;
        }
        total += part;
    }

    if (fits && opcode == WS_TRANSPORT_OPCODES_TEXT) {
        message.len = static_cast<uint16_t>(payload);
        xQueueSend(inQueue_, &message, 0);
    }
    return true;
}

}  // namespace lf
