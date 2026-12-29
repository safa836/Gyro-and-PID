// WifiControl.cpp
#include "WifiControl.h"

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "PidController.h"

namespace {


WebServer *gServer = nullptr;
WifiControl *gActiveInstance = nullptr;

bool ParseFiniteFloat(const String &text, float minVal, float maxVal, float &outVal) {
  if (text.length() == 0) {
    return false;
  }
  char *endPtr = nullptr;
  const float value = strtof(text.c_str(), &endPtr);
  if (endPtr == text.c_str() || *endPtr != '\0') {
    return false;
  }
  if (!isfinite(value) || value < minVal || value > maxVal) {
    return false;
  }
  outVal = value;
  return true;
}

// Conservative tuning limits; adjust to match your testbench.
constexpr float kMinGain = 0.0f;
constexpr float kMaxGain = 100.0f;
constexpr float kMinSetpointDeg = -45.0f;
constexpr float kMaxSetpointDeg = 45.0f;

// Minimal built-in bench UI served at "/" so you can verify telemetry and gains
// immediately without external tools.
const char kIndexHtml[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32 QuadBench</title>
  <style>
    body { font-family: sans-serif; margin: 16px; max-width: 520px; }
    .row { display: flex; gap: 8px; margin: 6px 0; align-items: center; }
    input { width: 90px; }
    pre { background: #111; color: #0f0; padding: 10px; border-radius: 6px; }
  </style>
</head>
<body>
  <h3>ESP32 1-Axis Testbench</h3>
  <pre id="tel">waiting for telemetry...</pre>
  <div class="row">
    Kp <input id="kp" type="number" step="0.01" value="1.0">
    Ki <input id="ki" type="number" step="0.01" value="0.0">
    Kd <input id="kd" type="number" step="0.01" value="0.0">
    <button onclick="sendGains()">Set Gains</button>
  </div>
  <div class="row">
    Setpoint (deg) <input id="sp" type="number" step="0.5" value="0">
    <button onclick="sendSp()">Set</button>
  </div>
  <div class="row">
    <button onclick="sendArm(1)">ARM</button>
    <button onclick="sendArm(0)">DISARM</button>
  </div>
<script>
async function poll() {
  try {
    const r = await fetch('/api/telemetry');
    const j = await r.json();
    document.getElementById('tel').textContent = JSON.stringify(j, null, 2);
  } catch (e) {}
}
async function sendGains() {
  const kp = document.getElementById('kp').value;
  const ki = document.getElementById('ki').value;
  const kd = document.getElementById('kd').value;
  await fetch(`/api/gains?kp=${kp}&ki=${ki}&kd=${kd}`, { method: 'POST' });
}
async function sendSp() {
  const sp = document.getElementById('sp').value;
  await fetch(`/api/setpoint?deg=${sp}`, { method: 'POST' });
}
async function sendArm(armed) {
  await fetch(`/api/arm?value=${armed}`, { method: 'POST' });
}
setInterval(poll, 100);
poll();
</script>
</body>
</html>
)HTML";

// Latest telemetry snapshot cached for GET /api/telemetry.
WifiTelemetry gLatestTelemetry{};

}  // namespace

WifiControl::WifiControl(const WifiConfig &config)
    : config_(config),
      activeMode_(config.mode),
      started_(false),
      lastTelemetryMs_(0U),
      hasPendingGains_(false),
      pendingKp_(0.0f),
      pendingKi_(0.0f),
      pendingKd_(0.0f),
      hasPendingSetpoint_(false),
      pendingSetpointDeg_(0.0f),
      hasPendingArm_(false),
      pendingArmed_(false) {}

bool WifiControl::Begin() {
  if (started_) {
    return true;
  }

  // Bring up Wi-Fi according to configured mode.
  bool networkUp = false;
  if (config_.mode == WifiMode::kStation) {
    networkUp = StartStation();
    if (!networkUp && config_.fallbackToAp) {
      networkUp = StartAccessPoint(config_.apFallbackSsid, config_.apFallbackPassword);
    }
  } else {
    networkUp = StartAccessPoint(config_.ssid, config_.password);
  }

  if (!networkUp) {
    return false;
  }

  // Create WebServer once for the configured port.
  if (gServer != nullptr) {
    delete gServer;
    gServer = nullptr;
  }
  gServer = new WebServer(config_.httpPort);
  gActiveInstance = this;

  gServer->on("/", HTTP_GET, []() {
    gServer->send_P(200, "text/html", kIndexHtml);
  });

  // Serve the latest telemetry snapshot as JSON.
  gServer->on("/api/telemetry", HTTP_GET, []() {
    char json[256];
    snprintf(
        json, sizeof(json),
        "{\"tMs\":%lu,\"rawDeg\":%.2f,\"filtDeg\":%.2f,\"gyroDps\":%.2f,"
        "\"spDeg\":%.2f,\"pid\":%.2f,\"leftUs\":%lu,\"rightUs\":%lu,\"armed\":%s}",
        static_cast<unsigned long>(gLatestTelemetry.timestampMs),
        static_cast<double>(gLatestTelemetry.rawAccelDeg),
        static_cast<double>(gLatestTelemetry.filteredAngleDeg),
        static_cast<double>(gLatestTelemetry.gyroDps),
        static_cast<double>(gLatestTelemetry.setpointDeg),
        static_cast<double>(gLatestTelemetry.pidOutput),
        static_cast<unsigned long>(gLatestTelemetry.leftPulseUs),
        static_cast<unsigned long>(gLatestTelemetry.rightPulseUs),
        gLatestTelemetry.armed ? "true" : "false");
    gServer->send(200, "application/json", json);
  });

  // Stage new PID gains (POST /api/gains?kp=1.0&ki=0.0&kd=0.0).
  gServer->on("/api/gains", HTTP_POST, []() {
    if (gActiveInstance == nullptr) {
      gServer->send(500, "text/plain", "not ready");
      return;
    }
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    if (!ParseFiniteFloat(gServer->arg("kp"), kMinGain, kMaxGain, kp) ||
        !ParseFiniteFloat(gServer->arg("ki"), kMinGain, kMaxGain, ki) ||
        !ParseFiniteFloat(gServer->arg("kd"), kMinGain, kMaxGain, kd)) {
      gServer->send(400, "text/plain", "invalid gains");
      return;
    }
    // Stage for main.cpp to consume safely.
    gActiveInstance->pendingKp_ = kp;
    gActiveInstance->pendingKi_ = ki;
    gActiveInstance->pendingKd_ = kd;
    gActiveInstance->hasPendingGains_ = true;
    gServer->send(200, "text/plain", "ok");
  });

  // Stage new setpoint (POST /api/setpoint?deg=5.0).
  gServer->on("/api/setpoint", HTTP_POST, []() {
    if (gActiveInstance == nullptr) {
      gServer->send(500, "text/plain", "not ready");
      return;
    }
    float sp = 0.0f;
    if (!ParseFiniteFloat(gServer->arg("deg"), kMinSetpointDeg, kMaxSetpointDeg, sp)) {
      gServer->send(400, "text/plain", "invalid setpoint");
      return;
    }
    gActiveInstance->pendingSetpointDeg_ = sp;
    gActiveInstance->hasPendingSetpoint_ = true;
    gServer->send(200, "text/plain", "ok");
  });

  // Stage arm/disarm request (POST /api/arm?value=1 or 0).
  gServer->on("/api/arm", HTTP_POST, []() {
    if (gActiveInstance == nullptr) {
      gServer->send(500, "text/plain", "not ready");
      return;
    }
    const String val = gServer->arg("value");
    if (val != "0" && val != "1") {
      gServer->send(400, "text/plain", "invalid arm value");
      return;
    }
    gActiveInstance->pendingArmed_ = (val == "1");
    gActiveInstance->hasPendingArm_ = true;
    gServer->send(200, "text/plain", "ok");
  });

  gServer->begin();
  started_ = true;
  return true;
}

void WifiControl::Poll() {
  if (!started_ || gServer == nullptr) {
    return;
  }
  gServer->handleClient();
}

void WifiControl::SendTelemetry(const WifiTelemetry &telemetry) {
  if (!started_) {
    return;
  }
  const uint32_t nowMs = millis();
  if ((nowMs - lastTelemetryMs_) < config_.telemetryIntervalMs) {
    return;
  }
  lastTelemetryMs_ = nowMs;
  gLatestTelemetry = telemetry;
}

bool WifiControl::ConsumeGains(PidGains &outGains) {
  if (!hasPendingGains_) {
    return false;
  }
  outGains.kp = pendingKp_;
  outGains.ki = pendingKi_;
  outGains.kd = pendingKd_;
  hasPendingGains_ = false;
  return true;
}

bool WifiControl::ConsumeSetpoint(float &outSetpointDeg) {
  if (!hasPendingSetpoint_) {
    return false;
  }
  outSetpointDeg = pendingSetpointDeg_;
  hasPendingSetpoint_ = false;
  return true;
}

bool WifiControl::ConsumeArmRequest(bool &outArmed) {
  if (!hasPendingArm_) {
    return false;
  }
  outArmed = pendingArmed_;
  hasPendingArm_ = false;
  return true;
}

bool WifiControl::IsConnectedOrHosting() const {
  if (!started_) {
    return false;
  }
  if (activeMode_ == WifiMode::kAccessPoint) {
    return true;
  }
  return WiFi.status() == WL_CONNECTED;
}

WifiMode WifiControl::ActiveMode() const {
  return activeMode_;
}

uint8_t WifiControl::ClientCount() const {
  if (!started_ || activeMode_ != WifiMode::kAccessPoint) {
    return 0U;
  }
  return WiFi.softAPgetStationNum();
}

size_t WifiControl::CopyIpAddress(char *outBuffer, size_t bufferSize) const {
  if (outBuffer == nullptr || bufferSize == 0U) {
    return 0U;
  }
  const IPAddress ip =
      (activeMode_ == WifiMode::kAccessPoint) ? WiFi.softAPIP() : WiFi.localIP();
  const int written =
      snprintf(outBuffer, bufferSize, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return (written > 0) ? static_cast<size_t>(written) : 0U;
}

bool WifiControl::StartAccessPoint(const char *ssid, const char *password) {
  if (ssid == nullptr || ssid[0] == '\0') {
    return false;
  }
  WiFi.mode(WIFI_AP);
  const bool ok = (password != nullptr && password[0] != '\0')
                      ? WiFi.softAP(ssid, password)
                      : WiFi.softAP(ssid);
  if (ok) {
    activeMode_ = WifiMode::kAccessPoint;
  }
  return ok;
}

bool WifiControl::StartStation() {
  if (config_.ssid == nullptr || config_.ssid[0] == '\0') {
    return false;
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(config_.ssid, config_.password);

  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < config_.connectTimeoutMs) {
    delay(100);
  }

  if (WiFi.status() == WL_CONNECTED) {
    activeMode_ = WifiMode::kStation;
    return true;
  }
  WiFi.disconnect(true);
  return false;
}