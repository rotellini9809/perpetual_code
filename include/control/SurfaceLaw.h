#pragma once
#include "shared/FlightTypes.h"
#include <array>
#include <cstdint>

namespace control {
constexpr uint32_t SurfaceLawVersion = 2; // Bump when the compiled law/state changes.
struct ControlInput {
  std::array<float,3> state{}; // z [m], vz [m/s], vertical acceleration bias [m/s^2].
  std::array<std::array<float,3>,3> covariance{}; // Same posterior update as state.
  float acceleration = 0; // Net vertical acceleration used in prediction, m/s^2.
  uint64_t timeUs = 0;
  float dtSeconds = 0;
  recovery::FlightPhase phase = recovery::FlightPhase::Pad;
  // Attitude, for surfaces other than airbrakes (fins, canards, flaps). BODY axes: +X tail -> nose.
  std::array<float,4> quaternion{{1,0,0,0}}; // w,x,y,z; rotates BODY -> NAV (Z up).
  std::array<float,3> euler{}; // Roll, pitch, yaw in rad, as in the flight CSV (there in degrees).
  float tiltRadians = 0; // Angle between the rocket's +X axis and the vertical.
  std::array<float,3> bodyRates{}; // Calibrated gyroscope, BODY rad/s.
  uint8_t channelMask = 0; // Servos reserved for the control surfaces: bit 0 = SERVO 1. Others are ignored.
  bool valid = false;
};
struct ControlOutput {
  std::array<float,4> opening{}; // Normalized calibrated travel [0,1]; no PWM API.
  bool valid = true;
};
// User-owned bounded controller memory. Reset on every disabled -> enabled edge.
struct LawState { std::array<float,4> memory{}; };
using UpdateLaw = ControlOutput (*)(const ControlInput &, LawState &);
ControlOutput updateSurfaces(const ControlInput &input, LawState &state);
}
