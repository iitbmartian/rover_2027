// One relay channel of the 2-channel relay module (Arduino calls).
#ifndef FIRMWARE__ESP32__BIOBOX__RELAY_OUTPUT_HPP_
#define FIRMWARE__ESP32__BIOBOX__RELAY_OUTPUT_HPP_

#include "Arduino.h"

#include "settings.h"

namespace biobox
{

// One relay channel. Active-low module: "on" pulls the pin LOW, "off" releases it (input, high
// impedance) so the module's own 5 V side keeps the channel fully off. The level is written
// before the pin becomes an output, so there is no glitch.
class RelayOutput
{
public:
  explicit RelayOutput(int pin)
  : pin_(pin) {}

  void Set(bool on)
  {
    if (known_ && on == on_) {return;}
    known_ = true;
    on_ = on;
#if RELAY_ACTIVE_LOW
    if (on) {
      digitalWrite(pin_, LOW);
      pinMode(pin_, OUTPUT);
    } else {
      pinMode(pin_, INPUT);
    }
#else
    digitalWrite(pin_, on ? HIGH : LOW);
    pinMode(pin_, OUTPUT);
#endif
  }

private:
  const int pin_;
  bool on_ = false;
  bool known_ = false;
};

}  // namespace biobox

#endif  // FIRMWARE__ESP32__BIOBOX__RELAY_OUTPUT_HPP_
