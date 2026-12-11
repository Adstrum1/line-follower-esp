#pragma once
#include "hal/NetHalInterfaces.h"
 
namespace lf {
 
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
};
 
}  // namespace lf
 