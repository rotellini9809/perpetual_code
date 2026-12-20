#pragma once
#include "navigation/VerticalKalman.h"
#include <array>

namespace navigation {
class FlightDetector {
public:
  void reset(const recovery::StateMachineSettings &settings = recovery::StateMachineSettings{});
  void update(float dt, float accelerationMagnitude, float bodyX, float gyroMagnitude,
              float barometerAltitude, float previousVerticalVelocity, float tiltRadians = 0);
  void confirmCoastVelocity(float velocity);
  // Confirmations are durations, independent of the IMU rate. Each is the time elapsed since the
  // first qualifying sample, so the interval before it (or a gap) never counts.
  // Launch and second-stage ignition: a sample above 3 g, then acceleration held above 1.5 g for 200 ms. The Hoppino flight
  // log peaks above 3 g for only 92 ms but holds about 2 g for its whole burn; hand shakes on the
  // bench stayed above 3 g for 34-57 ms and above 1.5 g for at most 90 ms.
  static constexpr float BoostTriggerMps2 = 3.0f * 9.81f, BoostHoldMps2 = 1.5f * 9.81f;
  static constexpr float BoostConfirmSeconds = 0.2f, CoastConfirmSeconds = 0.03f;
  static constexpr float ConfirmToleranceSeconds = 1e-4f; // Float sums of frame intervals.
  // Bistage: COAST collects this many velocity estimates; their median must exceed the configured
  // minimum, and a second ignition is accepted only afterwards.
  static constexpr unsigned CoastVelocitySampleCount = 8;
  static constexpr float BistageAbortTiltRadians = 40.0f*0.017453292519943295f; // 40 degrees.
  // DESCENT -> LANDED: about 1 g and a still gyro throughout, and the mean barometric altitude of
  // a 1 s block within 1 m of the previous block's (vertical speed below about 1 m/s): 2 s in all.
  // Single readings cannot be compared: barometer noise spreads them 2-4 m over 2 s, while a
  // 1 s mean (about 50 readings) varies by about 0.1 m. A steady descent under a canopy also
  // reads 1 g with a still gyro; its blocks differ by the descent rate in metres.
  static constexpr float LandedAccelerationToleranceMps2 = 2.0f, LandedGyroRadPerSecond = 0.5f;
  static constexpr float LandedBlockSeconds = 1.0f, LandedBlockChangeMeters = 1.0f;
  void interruptConfirmation() { boostElapsed_=coastElapsed_=-1; }
  // An ignition being confirmed (from PAD, or from COAST in the bistage machine). Navigation
  // already runs it as BOOST/BOOST 2, so the confirmation delay loses no velocity or attitude
  // weighting; if it is rejected, PAD pins the velocity again.
  bool launchPending() const { return phase_==Phase::Pad && boostElapsed_>=0; }
  Phase navigationPhase() const {
    if (boostElapsed_>=0 && phase_==Phase::Pad) return Phase::Boost;
    if (boostElapsed_>=0 && phase_==Phase::Coast) return Phase::Boost2;
    return phase_;
  }
  bool startsAllowed() const { return phase_!=Phase::Abort && !(settings_.bistage && phase_==Phase::Coast && coastVelocitySamples_<CoastVelocitySampleCount); }
  bool bistage() const { return settings_.bistage; }
  float velocityMedian() const { return coastVelocityMedian_; }
  recovery::AbortReason abortReason() const { return abortReason_; }
  Phase phase() const { return phase_; }
private:
  recovery::StateMachineSettings settings_;
  std::array<float,CoastVelocitySampleCount> coastVelocities_{};
  unsigned coastVelocitySamples_ = 0;
  float boostElapsed_ = -1, coastElapsed_ = -1; // -1: no qualifying sample yet.
  bool ignition(float magnitude, float dt);
  // Adds this sample to a confirmation; true once it has lasted `seconds`.
  static bool confirm(float &elapsed, float dt, float seconds) {
    elapsed = elapsed < 0 ? 0 : elapsed + dt;
    if (elapsed < seconds - ConfirmToleranceSeconds) return false;
    elapsed = -1; return true;
  }
  float coastVelocityMedian_ = 0;
  recovery::AbortReason abortReason_ = recovery::AbortReason::None;
  Phase phase_ = Phase::Pad;
  // Landing block in progress: elapsed still time and fresh barometer readings; mean of the last block.
  float landingBlockSeconds_ = 0, landingBlockSum_ = 0, landingPreviousMean_ = 0;
  unsigned landingBlockCount_ = 0;
  bool landingHavePrevious_ = false;
  void restartLanding() { landingBlockSeconds_=landingBlockSum_=0; landingBlockCount_=0; landingHavePrevious_=false; }
};
}
