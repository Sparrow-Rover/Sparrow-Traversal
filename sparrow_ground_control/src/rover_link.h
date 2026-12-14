// rover_link.h - the ONLY door between the app and a rover. The app REQUESTS; it never stops or safes anything.
// Stop and safing live on the Teensy (watchdogs, ELRS failsafe, drive-inhibit latch); mux priority is
// stop > teleop > Nav2. A stop request from here is a convenience, not a safety function.
// StandaloneLink = no rover. A ROS link (rclcpp: /Traverse action, stop-request topic, pose + battery subscriptions)
// implements the same interface later without touching the UI.
#pragma once
#include <QString>

struct StopResult {
  bool sent = false;
  QString reason;
};

class IRoverLink {
 public:
  virtual ~IRoverLink() = default;
  virtual QString name() const = 0;     // "standalone", "ros2", ...
  virtual bool connected() const = 0;
  virtual QString note() const = 0;
  virtual StopResult requestStop() = 0;  // publish a stop REQUEST; never a substitute for the hardware stop
};

class StandaloneLink final : public IRoverLink {
 public:
  QString name() const override { return QStringLiteral("standalone"); }
  bool connected() const override { return false; }
  QString note() const override { return QStringLiteral("No rover link. Planning is real; nothing can be sent to a rover from this build."); }
  StopResult requestStop() override {
    ++stopRequests_;
    return {false, QStringLiteral("standalone mode: no rover link, nothing was sent")};
  }
  int stopRequests() const { return stopRequests_; }
 private:
  int stopRequests_ = 0;
};
