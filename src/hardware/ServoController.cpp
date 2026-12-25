#include "hardware/ServoController.h"

#include "hardware/board_pins.h"

namespace {
constexpr uint16_t DEFAULT_MIN_PULSE_US = 1000;
constexpr uint16_t DEFAULT_MAX_PULSE_US = 2000;
}

ServoController::ServoController()
    : configs{
          {SERVO_PWM_1, DEFAULT_MIN_PULSE_US, DEFAULT_MAX_PULSE_US},
          {SERVO_PWM_2, DEFAULT_MIN_PULSE_US, DEFAULT_MAX_PULSE_US},
          {SERVO_PWM_3, DEFAULT_MIN_PULSE_US, DEFAULT_MAX_PULSE_US},
          {SERVO_PWM_4, DEFAULT_MIN_PULSE_US, DEFAULT_MAX_PULSE_US},
      } {}

void ServoController::begin() {
  for (const ServoConfig &config : configs) {
    digitalWrite(config.pin, LOW);
    pinMode(config.pin, OUTPUT);
  }

  // Remain detached at boot; the selected physical run commands assigned initial positions.
}

bool ServoController::setPulse(uint8_t channel, uint16_t microseconds) {
  if (!isValidChannel(channel)) {
    return false;
  }

  const uint8_t index = channelToIndex(channel);
  const uint16_t pulse = clampPulse(index, microseconds);
  if (!attachChannel(index,pulse)) {
    return false;
  }

  servoOutputs[index].writeMicroseconds(pulse);
  return true;
}

bool ServoController::stop(uint8_t channel) {
  if (!isValidChannel(channel)) {
    return false;
  }

  const uint8_t index = channelToIndex(channel);
  const uint8_t pin = configs[index].pin;

  if (servoOutputs[index].attached()) {
    servoOutputs[index].detach();
  }

  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  return true;
}

bool ServoController::isValidChannel(uint8_t channel) const {
  return channel >= 1 && channel <= CHANNEL_COUNT;
}

uint8_t ServoController::channelToIndex(uint8_t channel) const {
  return channel - 1;
}

uint16_t ServoController::clampPulse(uint8_t index, uint16_t microseconds) const {
  const ServoConfig &config = configs[index];
  if (microseconds < config.minPulse) {
    return config.minPulse;
  }

  if (microseconds > config.maxPulse) {
    return config.maxPulse;
  }

  return microseconds;
}

bool ServoController::attachChannel(uint8_t index, uint16_t initialPulse) {
  if (servoOutputs[index].attached()) {
    return true;
  }

  const ServoConfig &config = configs[index];
  const int result = servoOutputs[index].attach(config.pin, config.minPulse, config.maxPulse, initialPulse);
  return result >= 0;
}
