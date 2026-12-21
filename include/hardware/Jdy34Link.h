#pragma once
#include <cstddef>
#include <cstdint>

namespace bluetooth {
// Portable, nonblocking JDY-34 driver: startup checks, one-time setup of a factory module,
// verified renaming and the notification filter. UART IO belongs to MAIN.
// A module answering at 230400 baud is only queried at startup. Only a module that answers at the
// factory 9600 baud instead is configured (baud, names, single-link mode, notifications), at most
// once per power-up, then restarted and checked like any other module.
// Every startup also checks the SPP packet size (AT+MTU) and, with no radio link, sets the "compatible"
// one (MTU1) once per power-up: with the factory MTU0 several PC adapters lost replies and links.
// The first startup also restarts the module (AT+RESET) unless a radio link is up: a module can stop
// accepting connections while it still answers every query, and only a restart recovers it.
class Jdy34Link {
public:
  static constexpr uint32_t UartBaud = 230400, FactoryBaud = 9600;
  // Board names: "Perpetual" by default, or "Perpetual-" plus 1..4 letters, digits or '-'.
  // The BLE name is the same with "_BLE" appended, within the module's 18-byte limit.
  // A suffix of "default" selects "Perpetual".
  static bool boardName(const char *suffix, char *name, std::size_t capacity);
  void begin(uint32_t now, uint32_t settleMs = 250);
  const char *poll(uint32_t now); // At most one CRLF-terminated AT request.
  bool feed(char byte, uint32_t now); // True: one application line, without LF.
  void overflow(); // Invalidate the session and discard through the next LF.
  bool ready() const { return stage_ == Stage::Ready; }
  bool connected() const { return ready() && connectedChannels_ != 0; }
  const char *error() const { return error_; }
  uint32_t epoch() const { return epoch_; }
  const char *line() const { return line_; }
  std::size_t length() const { return completedLength_; }
  uint32_t uartBaud() const { return uartBaud_; } // MAIN reconfigures its UART when this changes.
  const char *name() const { return name_; } // SPP name read at startup; empty when unknown.
  bool configured() const { return configured_; } // A factory module was set up this power-up.
  int mtu() const { return mtu_; } // SPP packet size read at startup: 0, 1, or -1 when unknown.
  // Renaming: requestName() validates and queues; MAIN calls startRename() once the reply that
  // accepted the request has been sent, because the module drops its radio link to apply it.
  const char *requestName(const char *suffix);
  bool renamePending() const { return renamePending_; }
  void startRename(uint32_t now);
  const char *renameState() const { return renameState_; }
  const char *stageName() const; // Current or last step, to tell where startup stopped.
  // Diagnostics since power-up: module connect/disconnect notifications, and application lines
  // that arrived while no radio link was known (ignored).
  uint32_t connects() const { return connects_; }
  uint32_t disconnects() const { return disconnects_; }
  uint32_t linesWithoutLink() const { return linesWithoutLink_; }
private:
  enum class Stage { Settle, Handshake, Version, Mode, Notifications, Name, Status, Ready, Failed,
    SetupHandshake, SetupVersion, SetupStatus, SetupName, SetupBleName, SetupMode, SetupNotifications, SetupBaud, SetupReset,
    RenameHandshake, RenameName, RenameBleName, RenameCheckName, RenameCheckBleName, RenameReset, Mtu, MtuSet, BootReset };
  // After AT+RESET the module still answers for about 2 s before it reboots: wait for +START=OK, at most this long.
  static constexpr uint32_t RestartSettleMs = 4000;
  // The module sometimes ignores a request (the first after a quiet period, or one shortly after a
  // restart). Queries are repeated: the startup handshake for about 4 s, other queries 3 times.
  // Writes and resets are sent once: never repeat a setter whose outcome is unknown.
  static constexpr uint8_t StartupAttempts = 4, QueryAttempts = 3;
  Stage stage_ = Stage::Settle;
  char line_[130] = {};
  char notification_[64] = {};
  char name_[20] = {}, requestedName_[20] = {}, requestBuffer_[40] = {};
  std::size_t notificationLength_ = 0;
  std::size_t lineLength_ = 0, completedLength_ = 0;
  uint32_t stageSinceMs_ = 0, holdMs_ = 0; // No request before holdMs_ has elapsed since stageSinceMs_.
  uint32_t replyReceivedMs_ = 0, uartBaud_ = UartBaud;
  uint32_t epoch_ = 0; // Changes on every link session change: MAIN then resets its command session.
  // Bit n: radio channel n. knownChannels_ collects AT+STAT answers (255 once all 8 have answered).
  uint8_t connectedChannels_ = 0, knownChannels_ = 0, attempts_ = 0;
  uint32_t connects_ = 0, disconnects_ = 0, linesWithoutLink_ = 0; // Not cleared by begin().
  bool awaitingReply_ = false, replyMatched_ = false, statusAcked_ = false, discardLine_ = false;
  bool setupTried_ = false, configured_ = false, renamePending_ = false, mtuSetTried_ = false;
  bool bootResetDone_ = false, restarting_ = false; // restarting_: AT+RESET sent, +START=OK expected.
  int mtu_ = -1;
  const char *error_ = "STARTING";
  Stage failedAt_ = Stage::Settle; // Step that failed, kept while stage_ is Failed.
  const char *renameState_ = "None";
  bool setup() const { return stage_ >= Stage::SetupHandshake && stage_ <= Stage::SetupReset; }
  bool renaming() const { return stage_ >= Stage::RenameHandshake && stage_ <= Stage::RenameReset; }
  uint8_t attemptLimit() const;
  void wait(uint32_t now, uint32_t ms) { stageSinceMs_ = now; holdMs_ = ms; awaitingReply_ = false; }
  void fail(const char *error, uint32_t now);
  void restarted(uint32_t now) { bootResetDone_ = true; begin(now,RestartSettleMs); restarting_ = true; }
  void connections(uint8_t mask);
  void finishStartup() { stage_ = Stage::Ready; error_ = "None"; }
  bool advance(uint32_t now); // True: send the next request now.
  bool timedOut(uint32_t now); // True: send the next request now.
  const char *request();
  void reply(const char *text, bool printable, uint32_t now);
  bool event(const char *line, uint32_t now);
};
}
