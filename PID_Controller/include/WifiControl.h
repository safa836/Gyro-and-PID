// WifiControl.h
#ifndef WIFI_CONTROL_H
#define WIFI_CONTROL_H

#include <stddef.h>
#include <stdint.h>

// Forward declarations so WifiControl.h stays decoupled from PID internals.
struct PidGains;

enum class WifiMode : uint8_t {
  kAccessPoint = 0,  //AP
  kStation = 1       //STA
};

struct WifiConfig {
  WifiMode mode = WifiMode::kAccessPoint;

  // Used for AP SSID (when kAccessPoint) or router SSID (when kStation).
  const char *ssid = "ESP32-QuadBench";
  const char *password = "12345678";

  // Optional fallback to AP if STA fails to connect within connectTimeoutMs.
  bool fallbackToAp = true;
  const char *apFallbackSsid = "ESP32-QuadBench-Fallback";
  const char *apFallbackPassword = nullptr;

  uint16_t httpPort = 80;
  uint32_t connectTimeoutMs = 8000U;
  uint32_t telemetryIntervalMs = 40U;
};

struct WifiTelemetry {
  static constexpr uint8_t kMotorCount = 4U;

  uint32_t timestampMs = 0U;
  float rawAccelDeg = 0.0f;
  float filteredAngleDeg = 0.0f;
  float gyroDps = 0.0f;
  float setpointDeg = 0.0f;
  float pidOutput = 0.0f;
  uint32_t motorPulseUs[kMotorCount] = {1000U, 1000U, 1000U, 1000U};
  bool armed = false;
};

class WifiControl {
public:
  explicit WifiControl(const WifiConfig &config);

  bool Begin();
  void Poll();
  void SendTelemetry(const WifiTelemetry &telemetry);

  // Staged commands consumed by main.cpp on its control/safety tick.
  bool ConsumeGains(PidGains &outGains);
  bool ConsumeSetpoint(float &outSetpointDeg);
  bool ConsumeArmRequest(bool &outArmed);

  void StageGains(float kp, float ki, float kd);
  void StageSetpoint(float setpointDeg);
  void StageArmRequest(bool armed);
  const WifiTelemetry &LatestTelemetry() const;

  // Read-only status helpers for Serial logs or UI badges.
  bool IsConnectedOrHosting() const;
  WifiMode ActiveMode() const;
  uint8_t ClientCount() const;
  size_t CopyIpAddress(char *outBuffer, size_t bufferSize) const;

private:
  bool StartAccessPoint(const char *ssid, const char *password);
  bool StartStation();

  WifiConfig config_;
  WifiMode activeMode_ = WifiMode::kAccessPoint;
  bool started_ = false;
  uint32_t lastTelemetryMs_ = 0U;
  WifiTelemetry latestTelemetry_{};
  
  // Pending updates populated by HTTP/WebSocket handlers, cleared by Consume*().
  bool hasPendingGains_ = false;
  float pendingKp_ = 0.0f;
  float pendingKi_ = 0.0f;
  float pendingKd_ = 0.0f;

  bool hasPendingSetpoint_ = false;
  float pendingSetpointDeg_ = 0.0f;

  bool hasPendingArm_ = false;
  bool pendingArmed_ = false;
};

#endif  // WIFI_CONTROL_H