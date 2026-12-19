// Phone control for the momentum firmware: the ESP32 opens its own Wi-Fi
// hotspot and serves one page (mode, start/stop, set-up, tuning, live plot).
// USB is then only needed for the very first flash: later builds go over
// Wi-Fi (ArduinoOTA, env momentum_ota), only while the machine is idle.
//
// Threading: the web server runs in its own task on core 0 (with the Wi-Fi
// stack); the control loop stays alone on core 1. The two only meet through
// a command queue (web -> loop) and a snapshot struct (loop -> web), both
// guarded, so a slow phone can never stall the 500 Hz loop.
#pragma once

#include <Arduino.h>

namespace web {

struct Snapshot {
  uint32_t ms = 0;
  char mode = 'A';
  char state[10] = "SAFE";
  char fault[32] = "none";
  float thetaDeg = 0, rateDps = 0, xMm = 0, xDot = 0, omega = 0, volt = 0, accel = 0;
  bool zeroOk = false, focOk = false, rail = false, homed = false, minusOk = true, plusOk = true, gestures = true, loop = false;
  bool turnsKnown = false, still = true;
  float turns = 0;
};

// Console output that also goes to the phone (last ~1.5 kB).
class Console : public Print {
 public:
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* b, size_t n) override;
  String take();  // returns and clears what the phone has not seen yet
};

extern Console con;

void begin(bool enabled);                 // starts the hotspot + server task
void publish(const Snapshot& s);          // loop -> web (cheap, call at ~20 Hz)
bool nextCommand(char* buf, size_t len);  // web -> loop, non-blocking
const char* ssid();
bool otaBusy();  // a Wi-Fi firmware upload is running: keep every output off
void setOtaAllowed(bool ok);  // loop -> web: OTA uploads are only served while the machine is still
void flushCommands();  // drop every command still queued (called on STOP: nothing older than it runs)
bool takeStop();  // the phone's STOP button, outside the command queue (true once per press)

}  // namespace web
