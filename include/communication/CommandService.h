#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>
#include "diagnostics/BoardDiagnostics.h"

class CommandExtension {
public:
  virtual ~CommandExtension() = default;
  virtual bool dispatch(const char *command, const char *arguments, bool hasId, uint32_t id,
                        char *output, std::size_t capacity) = 0;
};

class CommandService {
public:
  static constexpr std::size_t MaxLine = 128;
  static constexpr std::size_t MaxReply = 1024;
  struct Status {
    uint32_t uptimeMs = 0;
    uint16_t batteryMv = UINT16_MAX;
    const char *powerMode="active";
    const char *powerError="None";
    uint32_t flashJedec = 0;
    bool flashIdentified = false;
    bool flashReady = false;
    bool configValid = false;
    bool recordingReady = false;
    bool estimateReplayActive = false;
    bool sensorHilActive = false;
    bool simulationActive = false;
    bool outputsActive = false;
    const char *outputMode = "VIRTUAL";
    bool imuReady = false, baroReady = false, imuSampleValid = false, baroSampleValid = false;
    uint8_t imuId = 0, baroId = 0;
    int32_t imuError = 0, baroError = 0;
    float pressurePa = std::numeric_limits<float>::quiet_NaN();
    float temperatureC = std::numeric_limits<float>::quiet_NaN();
    float accelMps2[3] = {}, gyroRadps[3] = {};
    uint32_t imuSampleAgeMs = 0, baroSampleAgeMs = 0;
    // Cumulative idle acquisition diagnostics, excluding flight/simulation work.
    uint32_t idlePolls = 0, idleReadUs = 0, idleReadMaxUs = 0;
    uint32_t idleImuSamples = 0, idleBaroSamples = 0;
    uint32_t idleLateGaps = 0, idleGapMaxUs = 0; // Poll gaps longer than one IMU period.
    uint32_t idleDtMinUs = 0, idleDtMaxUs = 0, idleSequenceGaps = 0, imuFifoOverruns = 0, imuFifoErrors = 0;
    const char *armingState = "disarmed", *flightMode = "none";
    int phase = -1;
    // Estimated attitude of the active run (tilt from BODY +X, upward vertical in BODY axes).
    bool attitudeValid = false; float tiltDeg = 0; float upBody[3] = {};
    bool gyroOnlyValid = false; float gyroOnlyTiltDeg = 0; float gyroOnlyUpBody[3] = {}; // `nav gyro start` (test builds).
    uint32_t gyroSamples = 0, gyroTarget = 0;
    const char *configError = "NotLoaded";
    uint32_t bluetoothBaud = 9600, bluetoothRxOverflows = 0;
    // Link diagnostics since power-up: radio connections and disconnections reported by the module,
    // command-session resets, lines ignored with no radio link or while a reply was still being sent,
    // and the Bluetooth command service counters (see Counters).
    uint32_t bluetoothConnects = 0, bluetoothDisconnects = 0, bluetoothSessionResets = 0;
    uint32_t bluetoothLinesWithoutLink = 0, bluetoothLinesWhileReplying = 0;
    uint32_t bluetoothRepeated = 0, bluetoothConflicts = 0, bluetoothDamaged = 0;
    bool bluetoothReady = false, bluetoothConnected = false;
    const char *bluetoothError = "NOT_INITIALIZED";
    const char *bluetoothName = ""; // Module SPP name read at startup; BLE adds "_BLE".
    const char *bluetoothRename = "None"; // None, PENDING, ACTIVE, OK or the failure code.
    bool bluetoothConfigured = false; // A factory module was set up during this power-up.
    int bluetoothMtu = -1; // Module SPP packet size read at startup (0 or 1); -1 unknown.
    const char *bluetoothStage = ""; // Startup step, or the step that failed.
    BoardDiagnostics *diagnostics = nullptr; // `diag`; refreshed on request.
  };
  // Consume one byte; true means one LF-terminated reply is ready.
  // Caller must deliver that reply before feeding more bytes.
  bool feed(char byte, const Status &status, char *reply, std::size_t capacity);
  void reset();
  void setExtension(CommandExtension *extension) { extension_ = extension; }
  // Link diagnostics since power-up; reset() keeps them.
  struct Counters {
    uint32_t repeated = 0; // Same ID and request again: answered from the cache (the reply was lost).
    uint32_t conflicts = 0; // ID_CONFLICT or STALE_REQUEST.
    uint32_t damaged = 0; // Lines rejected before parsing: control bytes, too long or a malformed ID.
  };
  const Counters &counters() const { return counters_; }
private:
  Counters counters_;
  CommandExtension *extension_ = nullptr;
  bool haveId_ = false;
  uint32_t lastId_ = 0;
  char lastRequest_[MaxLine + 1] = {};
  char lastReply_[MaxReply] = {};
  char line_[MaxLine + 1] = {};
  std::size_t length_ = 0;
  bool overflow_ = false;
  bool invalid_ = false;
  bool dispatch(const Status &status, char *reply, std::size_t capacity);
  bool localReply(const char *command, const char *arguments, bool identified, uint32_t id, const char *code,
                  const char *message, const Status &status, char *reply, std::size_t capacity);
};
