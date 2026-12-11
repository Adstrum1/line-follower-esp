#pragma once
#include "Types.h"

namespace lf {

struct IWifiHal {
  virtual ~IWifiHal() = default;
  virtual void setCredentials(const char* ssid, const char* password) = 0;
  virtual void setConnectEnabled(bool enabled) = 0;
  virtual bool getConnected() const = 0;                  // associated and has an IP
  virtual int8_t getRssi() const = 0;                     // dBm, 0 when not connected
};

struct IWebSocketHal {
  virtual ~IWebSocketHal() = default;
  virtual void setUri(const char* uri) = 0;               // ws://host:port/path
  virtual void setOpenEnabled(bool enabled) = 0;
  virtual bool getOpen() const = 0;
  virtual bool send(const char* data, size_t len) = 0;    // non-blocking, false = not open or queue full
  virtual size_t receive(char* buf, size_t maxLen) = 0;   // non-blocking, one message, 0 = none
};

}  // namespace lf