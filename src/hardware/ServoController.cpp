#include "hardware/ServoController.h"

#include "hardware/board_pins.h"

namespace {
constexpr uint8_t Pins[] = {SERVO_PWM_1, SERVO_PWM_2, SERVO_PWM_3, SERVO_PWM_4};
}

void ServoController::begin() {
  // Remain detached at boot; the selected physical run commands assigned initial positions.
  for (const uint8_t pin : Pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
}

bool ServoController::setPulse(uint8_t channel, uint16_t microseconds) {
  if (channel < 1 || channel > ChannelCount) {
    return false;
  }

  const uint8_t index = channel - 1;
  const uint16_t pulse = microseconds < MinPulseUs ? MinPulseUs : (microseconds > MaxPulseUs ? MaxPulseUs : microseconds);
  Servo &output = outputs_[index];
  if (!output.attached() && output.attach(Pins[index], MinPulseUs, MaxPulseUs, pulse) < 0) {
    return false;
  }

  output.writeMicroseconds(pulse);
  return true;
}

bool ServoController::stop(uint8_t channel) {
  if (channel < 1 || channel > ChannelCount) {
    return false;
  }

  const uint8_t index = channel - 1;
  if (outputs_[index].attached()) {
    outputs_[index].detach();
  }

  pinMode(Pins[index], OUTPUT);
  digitalWrite(Pins[index], LOW);
  return true;
}
