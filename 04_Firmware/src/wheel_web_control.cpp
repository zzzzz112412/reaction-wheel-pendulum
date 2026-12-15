#include <Arduino.h>
#include <SimpleFOC.h>
#include <WebServer.h>
#include <WiFi.h>

constexpr int M0_PWM_A = 32;
constexpr int M0_PWM_B = 33;
constexpr int M0_PWM_C = 25;
constexpr int MOTOR_ENABLE = 12;
constexpr int VIN_SENSE = 13;

constexpr int MOTOR_POLE_PAIRS = 7;
constexpr float ASSUMED_SUPPLY_VOLTAGE = 24.0f;  // 24 V supply (Wiring_Guide 2.1)
constexpr float VOLTAGE_LIMIT_MIN = 0.2f;
constexpr float VOLTAGE_LIMIT_MAX = 2.0f;
constexpr float DEFAULT_VOLTAGE_LIMIT = 0.7f;
constexpr float SPEED_LIMIT_RAD_S = 40.0f;
constexpr float RAMP_RAD_S2 = 8.0f;
constexpr uint32_t COMMAND_TIMEOUT_MS = 3000;
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;

const char *AP_SSID = "ProjectHubless_Wheel";
const char *AP_PASSWORD = "12345678";

BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, MOTOR_ENABLE);
WebServer server(80);

bool motorReady = false;
bool enabled = false;
float targetVelocityRadS = 0.0f;
float commandVelocityRadS = 0.0f;
float currentVelocityRadS = 0.0f;
float voltageLimit = DEFAULT_VOLTAGE_LIMIT;
uint32_t lastCommandMs = 0;
uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;
String serialLine;

float readVinVolts() {
  return analogReadMilliVolts(VIN_SENSE) * 8.5f / 1000.0f;
}

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

void stopMotor(const char *reason) {
  enabled = false;
  targetVelocityRadS = 0.0f;
  commandVelocityRadS = 0.0f;
  currentVelocityRadS = 0.0f;
  if (motorReady) {
    motor.move(0.0f);
    motor.disable();
  }
  Serial.print("STOP: ");
  Serial.println(reason);
}

bool prepareMotor() {
  if (motorReady) return true;

  const float vinSense = readVinVolts();

  driver.voltage_power_supply = ASSUMED_SUPPLY_VOLTAGE;
  driver.init();

  motor.linkDriver(&driver);
  motor.voltage_limit = voltageLimit;
  motor.velocity_limit = SPEED_LIMIT_RAD_S;
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
  motor.disable();

  motorReady = true;
  Serial.printf("Motor ready. Manual 12V mode. VIN_sense=%.2f V, voltage_limit=%.2f V\n",
                vinSense, voltageLimit);
  return true;
}

String jsonState() {
  String json = "{";
  json += "\"enabled\":";
  json += enabled ? "true" : "false";
  json += ",\"ready\":";
  json += motorReady ? "true" : "false";
  json += ",\"vin\":";
  json += String(readVinVolts(), 2);
  json += ",\"target\":";
  json += String(targetVelocityRadS, 2);
  json += ",\"command\":";
  json += String(commandVelocityRadS, 2);
  json += ",\"actualCommand\":";
  json += String(currentVelocityRadS, 2);
  json += ",\"voltageLimit\":";
  json += String(voltageLimit, 2);
  json += ",\"timeoutMs\":";
  json += String(millis() - lastCommandMs);
  json += "}";
  return json;
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Project Hubless Wheel Control</title>
  <style>
    :root{font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:#111;background:#f5f7f8}
    body{margin:0;padding:18px;max-width:720px;margin-inline:auto}
    h1{font-size:24px;margin:0 0 16px}
    .panel{background:#fff;border:1px solid #dde3e7;border-radius:8px;padding:16px;margin:12px 0;box-shadow:0 1px 4px #0001}
    .row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
    button{border:0;border-radius:8px;padding:13px 16px;font-size:16px;font-weight:700;background:#e8edf2;color:#111}
    button.primary{background:#1565c0;color:#fff}
    button.stop{background:#c62828;color:#fff}
    button.dir{background:#263238;color:#fff}
    button:active{transform:translateY(1px)}
    input[type=range]{width:100%}
    .value{font-variant-numeric:tabular-nums;font-size:30px;font-weight:800}
    .muted{color:#667;font-size:14px}
    .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
    .metric{background:#f3f6f8;border-radius:8px;padding:10px}
    .metric b{display:block;font-size:18px}
    .ok{color:#087f23}.bad{color:#b71c1c}
  </style>
</head>
<body>
  <h1>Project Hubless 飞轮控制台</h1>

  <div class="panel">
    <div class="row">
      <button id="run" class="primary">启动</button>
      <button id="stop" class="stop">急停</button>
      <button id="dir" class="dir">反向</button>
    </div>
    <p class="muted">网页断开超过 3 秒会自动停机。点启动时如果速度还是 0，会自动用 3 rad/s 做低速测试。</p>
    <p id="message" class="muted"></p>
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>目标速度</span>
      <span class="value"><span id="speedText">0</span> rad/s</span>
    </div>
    <input id="speed" type="range" min="0" max="40" value="0" step="0.5">
    <div class="row">
      <button data-speed="3">3</button>
      <button data-speed="6">6</button>
      <button data-speed="10">10</button>
      <button data-speed="15">15</button>
      <button data-speed="25">25</button>
    </div>
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>电压限制</span>
      <span><b id="voltText">0.7</b> V</span>
    </div>
    <input id="volt" type="range" min="0.2" max="2.0" value="0.7" step="0.1">
  </div>

  <div class="panel grid">
    <div class="metric">状态 <b id="enabled">--</b></div>
    <div class="metric">VIN <b id="vin">--</b></div>
    <div class="metric">当前命令 <b id="cmd">--</b></div>
    <div class="metric">超时计数 <b id="timeout">--</b></div>
  </div>

  <script>
    const speed = document.querySelector('#speed');
    const volt = document.querySelector('#volt');
    const message = document.querySelector('#message');
    let sign = 1;
    let running = false;

    function desiredSpeed(){ return sign * Number(speed.value); }

    async function sendControl(extra={}) {
      const params = new URLSearchParams({
        enabled: running ? '1' : '0',
        target: desiredSpeed().toFixed(2),
        voltage: Number(volt.value).toFixed(2),
        ...extra
      });
      const r = await fetch('/api/control?' + params.toString()).catch(()=>null);
      if (!r) {
        message.textContent = '命令发送失败：当前设备可能没有连在 ESP32 的 Wi-Fi 上。';
        return null;
      }
      const s = await r.json();
      if (running && !s.enabled) {
        message.textContent = '电机拒绝启动：检查 12V 电源是否接好，以及 VIN 读数是否高于 10.5V。';
      } else {
        message.textContent = '';
      }
      return s;
    }

    async function poll() {
      const r = await fetch('/api/state').catch(()=>null);
      if (!r) return;
      const s = await r.json();
      document.querySelector('#enabled').textContent = s.enabled ? 'RUN' : 'STOP';
      document.querySelector('#enabled').className = s.enabled ? 'ok' : 'bad';
      document.querySelector('#vin').textContent = s.vin.toFixed(2) + ' V';
      document.querySelector('#cmd').textContent = s.actualCommand.toFixed(2) + ' rad/s';
      document.querySelector('#timeout').textContent = s.timeoutMs + ' ms';
      document.querySelector('#voltText').textContent = Number(volt.value).toFixed(1);
      document.querySelector('#speedText').textContent = desiredSpeed().toFixed(1);
    }

    document.querySelector('#run').onclick = async () => {
      if (Number(speed.value) === 0) speed.value = 3;
      running = true;
      await sendControl();
      poll();
    };
    document.querySelector('#stop').onclick = async () => { running = false; speed.value = 0; await sendControl({stop:'1'}); };
    document.querySelector('#dir').onclick = async () => { sign *= -1; await sendControl(); };
    speed.oninput = async () => { await sendControl(); poll(); };
    volt.oninput = async () => { await sendControl(); poll(); };
    document.querySelectorAll('[data-speed]').forEach(b => b.onclick = async () => {
      speed.value = b.dataset.speed;
      running = true;
      await sendControl();
      poll();
    });
    setInterval(() => { if (running) sendControl(); poll(); }, 500);
    poll();
  </script>
</body>
</html>
)HTML";

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleState() {
  server.send(200, "application/json", jsonState());
}

void handleControl() {
  if (server.hasArg("voltage")) {
    voltageLimit = clampFloat(server.arg("voltage").toFloat(), VOLTAGE_LIMIT_MIN,
                              VOLTAGE_LIMIT_MAX);
    if (motorReady) motor.voltage_limit = voltageLimit;
  }

  if (server.hasArg("target")) {
    targetVelocityRadS =
        clampFloat(server.arg("target").toFloat(), -SPEED_LIMIT_RAD_S,
                   SPEED_LIMIT_RAD_S);
  }

  if (server.hasArg("stop")) {
    stopMotor("web emergency stop");
  } else if (server.hasArg("enabled") && server.arg("enabled") == "1") {
    if (prepareMotor()) {
      enabled = true;
      motor.enable();
      lastCommandMs = millis();
    }
  } else {
    stopMotor("web disabled");
  }

  lastCommandMs = millis();
  server.send(200, "application/json", jsonState());
}

void setupWifiAndServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/control", handleControl);
  server.begin();
  Serial.print("WiFi AP: ");
  Serial.println(AP_SSID);
  Serial.print("Password: ");
  Serial.println(AP_PASSWORD);
  Serial.print("Open: http://");
  Serial.println(WiFi.softAPIP());
}

void handleSerialCommand(String command) {
  command.trim();
  command.toUpperCase();
  if (command == "STOP" || command == "S") {
    stopMotor("serial stop");
  } else if (command == "STATUS") {
    Serial.println(jsonState());
  } else if (command == "RUN") {
    if (prepareMotor()) {
      enabled = true;
      motor.enable();
      lastCommandMs = millis();
    }
  } else if (command.startsWith("T")) {
    targetVelocityRadS =
        clampFloat(command.substring(1).toFloat(), -SPEED_LIMIT_RAD_S,
                   SPEED_LIMIT_RAD_S);
    lastCommandMs = millis();
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleSerialCommand(serialLine);
      serialLine = "";
    } else {
      serialLine += c;
    }
  }
}

void updateMotor() {
  const uint32_t nowUs = micros();
  float dt = (nowUs - lastControlUs) / 1000000.0f;
  if (lastControlUs == 0 || dt <= 0.0f || dt > 0.1f) dt = 0.001f;
  lastControlUs = nowUs;

  if (!enabled) return;

  if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotor("command timeout");
    return;
  }

  commandVelocityRadS =
      clampFloat(targetVelocityRadS, -SPEED_LIMIT_RAD_S, SPEED_LIMIT_RAD_S);
  const float maxStep = RAMP_RAD_S2 * dt;
  const float error = commandVelocityRadS - currentVelocityRadS;
  if (fabsf(error) <= maxStep) {
    currentVelocityRadS = commandVelocityRadS;
  } else {
    currentVelocityRadS += (error > 0.0f ? maxStep : -maxStep);
  }

  motor.move(currentVelocityRadS);
}

void printTelemetry() {
  if (millis() - lastTelemetryMs < TELEMETRY_PERIOD_MS) return;
  lastTelemetryMs = millis();
  Serial.printf("enabled=%d vin=%.2fV target=%.2f cmd=%.2f vlim=%.2f\n",
                enabled ? 1 : 0, readVinVolts(), targetVelocityRadS,
                currentVelocityRadS, voltageLimit);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  analogReadResolution(12);
  pinMode(MOTOR_ENABLE, OUTPUT);
  digitalWrite(MOTOR_ENABLE, LOW);

  setupWifiAndServer();

  Serial.println();
  Serial.println("Project Hubless Pendulum - wheel web control");
  Serial.println("Default state is STOP. Use web UI to start.");
  Serial.println("Serial fallback: RUN, T5, T-5, STOP, STATUS");
  Serial.printf("VIN=%.2f V\n", readVinVolts());
}

void loop() {
  server.handleClient();
  readSerialCommands();
  updateMotor();
  printTelemetry();
}
