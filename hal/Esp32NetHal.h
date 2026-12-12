#pragma once
#include <atomic>
#include <stdint.h>
#include "hal/NetHalInterfaces.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_event.h"
#include "esp_transport.h"

namespace lf {

struct NetMessage {
  uint16_t len;
  char data[256];
};

class Esp32NetHal : public IWifiHal, public IWebSocketHal {
 public:
  void begin();

  void setCredentials(const char* ssid, const char* password) override;
  void setConnectEnabled(bool enabled) override;
  bool getConnected() const override;
  int8_t getRssi() const override;

  void setUri(const char* uri) override;
  void setOpenEnabled(bool enabled) override;
  bool getOpen() const override;
  bool send(const char* data, size_t len) override;
  size_t receive(char* buf, size_t maxLen) override;

 private:
  static void onEvent(void* arg, esp_event_base_t base, int32_t id, void* data);
  static void taskEntry(void* arg);
  void taskLoop();
  bool openSocket();
  void closeSocket();
  bool sendPending();
  bool readSocket();
  void clearOutgoing();

  std::atomic<bool> connected_{false};
  std::atomic<bool> connecting_{false};
  std::atomic<bool> open_{false};
  std::atomic<bool> opening_{false};
  std::atomic<bool> openRequest_{false};
  std::atomic<bool> closeRequest_{false};
  char uri_[96] = {0};
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  QueueHandle_t outQueue_ = nullptr;
  QueueHandle_t inQueue_ = nullptr;
  esp_transport_handle_t tcp_ = nullptr;
  esp_transport_handle_t ws_ = nullptr;
};

}  // namespace lf
