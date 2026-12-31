#include "WifiControl.h"

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "PidController.h"

namespace {

constexpr float kMinGain = 0.0f;
constexpr float kMaxGain = 500.0f;
constexpr float kMinSetpointDeg = -90.0f;
constexpr float kMaxSetpointDeg = 90.0f;
constexpr uint32_t kDefaultMinPulseUs = 1000U;

WebServer *gServer = nullptr;
WifiControl *gActiveInstance = nullptr;

static const char kIndexHtml[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>ESP32 Quad Bench Configurator</title>
  <style>
    body { font-family: sans-serif; margin: 16px; background: #12161f; color: #e6edf3; }
    .row { display: flex; gap: 12px; flex-wrap: wrap; margin-bottom: 12px; }
    .card { background: #1b2230; padding: 12px 16px; border-radius: 8px; }
    input { width: 80px; margin-right: 8px; }
    button { padding: 6px 12px; margin-right: 6px; cursor: pointer; }
  </style>
</head>
<body>
  <h2>Quad 1-Axis PID Bench (4 Motors)</h2>
  <div class="row">
    <div class="card">
      <strong>Angle (deg):</strong> <span id="filt">0.00</span> (raw <span id="raw">0.00</span>)<br>
      <strong>Gyro (dps):</strong> <span id="gyro">0.00</span> | <strong>PID Out:</strong> <span id="pid">0.00</span><br>
      <strong>Armed:</strong> <span id="armed">false</span>
    </div>
    <div class="card">
      <strong>Motors (us):</strong> <span id="motors">1000, 1000, 1000, 1000</span>
    </div>
  </div>
  <div class="row">
    <div class="card">
      Kp <input id="kp" type="number" step="0.05" value="1.0">
      Ki <input id="ki" type="number" step="0.01" value="0.0">
      Kd <input id="kd" type="number" step="0.01" value="0.0">
      <button onclick="sendGains()">Set Gains</button>
    </div>
    <div class="card">
      Setpoint <input id="sp" type="number" step="0.5" value="0.0">
      <button onclick="sendSetpoint()">Set Setpoint</button>
    </div>
    <div class="card">
      <button onclick="sendArm(1)">ARM</button>
      <button onclick="sendArm(0)">DISARM</button>
    </div>
  </div>
  <script>
    async function sendGains() {
      const q = `kp=${encodeURIComponent(kp.value)}&ki=${encodeURIComponent(ki.value)}&kd=${encodeURIComponent(kd.value)}`;
      await fetch(`/api/gains?${q}`, { method: 'POST' });
    }
    async function sendSetpoint() {
      await fetch(`/api/setpoint?deg=${encodeURIComponent(sp.value)}`, { method: 'POST' });
    }
    async function sendArm(state) {
      await fetch(`/api/arm?state=${encodeURIComponent(state)}`, { method: 'POST' });
    }
    setInterval(async () => {
      try {
        const r = await fetch('/api/telemetry');
        const d = await r.json();
        raw.textContent = Number(d.rawAccelDeg).toFixed(2);
        filt.textContent = Number(d.filteredAngleDeg).toFixed(2);
        gyro.textContent = Number(d.gyroDps).toFixed(2);
        pid.textContent = Number(d.pidOutput).toFixed(2);
        armed.textContent = d.armed ? 'true' : 'false';
        motors.textContent = Array.isArray(d.motors) ? d.motors.join(', ') : '';
      } catch (_) {}
    }, 100);
  </script>
</body>
</html>
)HTML";

bool ParseFiniteFloat(const char *str, float minVal, float maxVal, float &outVal) {
  if (str == nullptr || *str == '\0') {
    return false;
  }
  while (isspace(static_cast<unsigned char>(*str))) {
    ++str;
  }
  char *endPtr = nullptr;
  errno = 0;
  const float parsed = strtof(str, &endPtr);
  if (errno != 0 || endPtr == str || !isfinite(parsed)) {
    return false;
  }
  while (isspace(static_cast<unsigned char>(*endPtr))) {
    ++endPtr;
  }
  if (*endPtr != '\0') {
    return false;
  }
  if (parsed < minVal) {
    outVal = minVal;
  } else if (parsed > maxVal) {
    outVal = maxVal;
  } else {
    outVal = parsed;
  }
  return true;
}

void HandleRoot() {
  if (gServer == nullptr) {
    return;
  }
  gServer->send_P(200, "text/html", kIndexHtml);
}

void HandleTelemetry() {
  if (gServer == nullptr || gActiveInstance == nullptr) {
    return;
  }
  const WifiTelemetry &t = gActiveInstance->LatestTelemetry();
  char json[320];
  const int n = snprintf(
      json,
      sizeof(json),
      "{\"timestampMs\":%lu,\"rawAccelDeg\":%.3f,\"filteredAngleDeg\":%.3f,"
      "\"gyroDps\":%.3f,\"setpointDeg\":%.3f,\"pidOutput\":%.3f,"
      "\"motors\":[%lu,%lu,%lu,%lu],\"armed\":%s}",
      static_cast<unsigned long>(t.timestampMs),
      static_cast<double>(t.rawAccelDeg),
      static_cast<double>(t.filteredAngleDeg),
      static_cast<double>(t.gyroDps),
      static_cast<double>(t.setpointDeg),
      static_cast<double>(t.pidOutput),
      static_cast<unsigned long>(t.motorPulseUs[0]),
      static_cast<unsigned long>(t.motorPulseUs[1]),
      static_cast<unsigned long>(t.motorPulseUs[2]),
      static_cast<unsigned long>(t.motorPulseUs[3]),
      t.armed ? "true" : "false");
  if (n > 0 && static_cast<size_t>(n) < sizeof(json)) {
    gServer->send(200, "application/json", json);
  } else {
    gServer->send(500, "application/json", "{\"ok\":false,\"error\":\"encode\"}");
  }
}

void HandleGains() {
  if (gServer == nullptr || gActiveInstance == nullptr) {
    return;
  }
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;

  const bool okKp = gServer->hasArg("kp") &&
                    ParseFiniteFloat(gServer->arg("kp").c_str(), kMinGain, kMaxGain, kp);
  const bool okKi = gServer->hasArg("ki") &&
                    ParseFiniteFloat(gServer->arg("ki").c_str(), kMinGain, kMaxGain, ki);
  const bool okKd = gServer->hasArg("kd") &&
                    ParseFiniteFloat(gServer->arg("kd").c_str(), kMinGain, kMaxGain, kd);

  if (!okKp || !okKi || !okKd) {
    gServer->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_gains\"}");
    return;
  }

  gActiveInstance->StageGains(kp, ki, kd);
  gServer->send(200, "application/json", "{\"ok\":true}");
}

void HandleSetpoint() {
  if (gServer == nullptr || gActiveInstance == nullptr) {
    return;
  }
  float deg = 0.0f;
  if (!gServer->hasArg("deg") ||
      !ParseFiniteFloat(gServer->arg("deg").c_str(), kMinSetpointDeg, kMaxSetpointDeg, deg)) {
    gServer->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_setpoint\"}");
    return;
  }

  gActiveInstance->StageSetpoint(deg);
  gServer->send(200, "application/json", "{\"ok\":true}");
}

void HandleArm() {
  if (gServer == nullptr || gActiveInstance == nullptr) {
    return;
  }
  if (!gServer->hasArg("state")) {
    gServer->send(400, "application/json", "{\"ok\":false,\"error\":\"missing_state\"}");
    return;
  }
  const String s = gServer->arg("state");
  bool armed = false;
  if (s == "1" || s == "true" || s == "arm") {
    armed = true;
  } else if (s == "0" || s == "false" || s == "disarm") {
    armed = false;
  } else {
    gServer->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_state\"}");
    return;
  }

  gActiveInstance->StageArmRequest(armed);
  gServer->send(200, "application/json", "{\"ok\":true}");
}

}  // namespace

WifiControl::WifiControl(const WifiConfig &config) : config_(config) {
  for (uint8_t i = 0; i < WifiTelemetry::kMotorCount; ++i) {
    latestTelemetry_.motorPulseUs[i] = kDefaultMinPulseUs;
  }
}

bool WifiControl::Begin() {
  gActiveInstance = this;
  started_ = false;

  bool netOk = false;
  if (config_.mode == WifiMode::kStation) {
    netOk = StartStation();
    if (!netOk && config_.fallbackToAp) {
      netOk = StartAccessPoint(config_.apFallbackSsid, config_.apFallbackPassword);
    }
  } else {
    netOk = StartAccessPoint(config_.ssid, config_.password);
  }

  if (!netOk) {
    return false;
  }

  if (gServer != nullptr) {
    delete gServer;
    gServer = nullptr;
  }

  gServer = new WebServer(config_.httpPort);
  gServer->on("/", HTTP_GET, HandleRoot);
  gServer->on("/api/telemetry", HTTP_GET, HandleTelemetry);
  gServer->on("/api/gains", HTTP_POST, HandleGains);
  gServer->on("/api/setpoint", HTTP_POST, HandleSetpoint);
  gServer->on("/api/arm", HTTP_POST, HandleArm);
  gServer->begin();

  started_ = true;
  return true;
}

bool WifiControl::StartAccessPoint(const char *ssid, const char *password) {
  if (ssid == nullptr || *ssid == '\0') {
    return false;
  }
  WiFi.mode(WIFI_AP);
  const bool ok = (password != nullptr && strlen(password) >= 8)
                      ? WiFi.softAP(ssid, password)
                      : WiFi.softAP(ssid);
  if (ok) {
    activeMode_ = WifiMode::kAccessPoint;
  }
  return ok;
}

bool WifiControl::StartStation() {
  if (config_.ssid == nullptr || *config_.ssid == '\0') {
    return false;
  }
  WiFi.mode(WIFI_STA);
  if (config_.password != nullptr && *config_.password != '\0') {
    WiFi.begin(config_.ssid, config_.password);
  } else {
    WiFi.begin(config_.ssid);
  }

  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if ((millis() - startMs) >= config_.connectTimeoutMs) {
      return false;
    }
    delay(50);
  }
  activeMode_ = WifiMode::kStation;
  return true;
}

void WifiControl::Poll() {
  if (!started_ || gServer == nullptr) {
    return;
  }
  gServer->handleClient();
}

void WifiControl::SendTelemetry(const WifiTelemetry &telemetry) {
  const uint32_t nowMs = millis();
  if (lastTelemetryMs_ != 0U && (nowMs - lastTelemetryMs_) < config_.telemetryIntervalMs) {
    return;
  }
  lastTelemetryMs_ = nowMs;
  latestTelemetry_ = telemetry;
}

void WifiControl::StageGains(float kp, float ki, float kd) {
  pendingKp_ = kp;
  pendingKi_ = ki;
  pendingKd_ = kd;
  hasPendingGains_ = true;
}

void WifiControl::StageSetpoint(float setpointDeg) {
  pendingSetpointDeg_ = setpointDeg;
  hasPendingSetpoint_ = true;
}

void WifiControl::StageArmRequest(bool armed) {
  pendingArmed_ = armed;
  hasPendingArm_ = true;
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

const WifiTelemetry &WifiControl::LatestTelemetry() const {
  return latestTelemetry_;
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
  if (!started_) {
    return 0U;
  }
  if (activeMode_ == WifiMode::kAccessPoint) {
    return WiFi.softAPgetStationNum();
  }
  return (WiFi.status() == WL_CONNECTED) ? 1U : 0U;
}

size_t WifiControl::CopyIpAddress(char *outBuffer, size_t bufferSize) const {
  if (outBuffer == nullptr || bufferSize == 0U) {
    return 0U;
  }
  const IPAddress ip = (activeMode_ == WifiMode::kAccessPoint)
                           ? WiFi.softAPIP()
                           : WiFi.localIP();
  const String ipStr = ip.toString();
  const size_t len = ipStr.length();
  const size_t copyLen = (len < (bufferSize - 1U)) ? len : (bufferSize - 1U);
  memcpy(outBuffer, ipStr.c_str(), copyLen);
  outBuffer[copyLen] = '\0';
  return copyLen;
}