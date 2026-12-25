#pragma once

#include <Arduino.h>
#include <Servo.h>

// The four servo PWM outputs (channels 1..4). Pulses are clamped to 1000..2000 us; stop() detaches
// the PWM and drives the pin LOW. Outputs stay detached until the first setPulse().
class ServoController {
public:
  void begin();
  bool setPulse(uint8_t channel, uint16_t microseconds);
  bool stop(uint8_t channel);

private:
  static constexpr uint8_t ChannelCount = 4;
  static constexpr uint16_t MinPulseUs = 1000;
  static constexpr uint16_t MaxPulseUs = 2000;
  Servo outputs_[ChannelCount];
};
