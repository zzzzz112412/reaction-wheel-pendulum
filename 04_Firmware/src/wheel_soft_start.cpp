#include <Arduino.h>
#include <SimpleFOC.h>
#include <WebServer.h>
#include <WiFi.h>

constexpr int M0_PWM_A = 32;
constexpr int M0_PWM_B = 33;
constexpr int M0_PWM_C = 25;
constexpr int MOTOR_ENABLE = 12;

constexpr int MOTOR_POLE_PAIRS = 7;
constexpr float SUPPLY_VOLTAGE = 24.0f;  // 24 V supply (Wiring_Guide 2.1)
constexpr float SPEED_LIMIT_RAD_S = 80.0f;
constexpr float ACCEL_MIN = 0.1f;
constexpr float ACCEL_MAX = 12.0f;
constexpr float VOLTAGE_MIN = 0.4f;
constexpr float VOLTAGE_MAX = 6.0f;
constexpr float DEFAULT_RUN_VOLTAGE = 2.5f;
constexpr float DEFAULT_BOOST_VOLTAGE = 4.0f;
constexpr float DEFAULT_ACCEL = 1.0f;
constexpr uint32_t COMMAND_TIMEOUT_MS = 4000;
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;
constexpr uint32_t BOOST_TIME_MS = 1800;

const char *AP_SSID = "ProjectHubless_SoftStart";
const char *AP_PASSWORD = "12345678";

BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, MOTOR_ENABLE);
WebServer server(80);

bool ready = false;
bool running = false;
bool boostActive = false;
float targetSpeed = 0.0f;
float currentSpeed = 0.0f;
float angleCommand = 0.0f;
float runVoltage = DEFAULT_RUN_VOLTAGE;
float boostVoltage = DEFAULT_BOOST_VOLTAGE;
float accelLimit = DEFAULT_ACCEL;
uint32_t runStartMs = 0;
uint32_t lastCommandMs = 0;
uint32_t lastLoopUs = 0;
uint32_t lastTelemetryMs = 0;
String serialLine;

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

void stopMotor(const char *reason) {
  running = false;
  boostActive = false;
  targetSpeed = 0.0f;
  currentSpeed = 0.0f;
  if (ready) {
    motor.move(angleCommand);
    motor.disable();
  }
  Serial.print("STOP: ");
  Serial.println(reason);
}

void prepareMotor() {
  if (ready) return;
  pinMode(MOTOR_ENABLE, OUTPUT);
  digitalWrite(MOTOR_ENABLE, LOW);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = VOLTAGE_MAX;
  driver.init();

  motor.linkDriver(&driver);
  motor.voltage_limit = runVoltage;
  motor.velocity_limit = SPEED_LIMIT_RAD_S;
  motor.controller = MotionControlType::angle_openloop;
  motor.init();
  motor.disable();

  ready = true;
  Serial.println("Wheel soft-start ready: open-loop angle ramp");
}

void applySettingsFromRequest() {
  if (server.hasArg("runVoltage")) {
    runVoltage =
        clampFloat(server.arg("runVoltage").toFloat(), VOLTAGE_MIN, VOLTAGE_MAX);
  }
  if (server.hasArg("boostVoltage")) {
    boostVoltage = clampFloat(server.arg("boostVoltage").toFloat(), VOLTAGE_MIN,
                              VOLTAGE_MAX);
  }
  if (server.hasArg("accel")) {
    accelLimit = clampFloat(server.arg("accel").toFloat(), ACCEL_MIN, ACCEL_MAX);
  }
  if (server.hasArg("target")) {
    targetSpeed = clampFloat(server.arg("target").toFloat(), -SPEED_LIMIT_RAD_S,
                             SPEED_LIMIT_RAD_S);
  }
}

String jsonState() {
  String json = "{";
  json += "\"ready\":";
  json += ready ? "true" : "false";
  json += ",\"running\":";
  json += running ? "true" : "false";
  json += ",\"boost\":";
  json += boostActive ? "true" : "false";
  json += ",\"target\":";
  json += String(targetSpeed, 2);
  json += ",\"current\":";
  json += String(currentSpeed, 2);
  json += ",\"angle\":";
  json += String(angleCommand, 2);
  json += ",\"runVoltage\":";
  json += String(runVoltage, 2);
  json += ",\"boostVoltage\":";
  json += String(boostVoltage, 2);
  json += ",\"accel\":";
  json += String(accelLimit, 2);
  json += ",\"timeoutMs\":";
  json += String(millis() - lastCommandMs);
  json += "}";
  return json;
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Project Hubless Soft Start</title>
  <style>
    :root{font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:#111;background:#f5f7f8}
    body{margin:0;padding:18px;max-width:760px;margin-inline:auto}
    h1{font-size:24px;margin:0 0 12px}
    .panel{background:#fff;border:1px solid #dde3e7;border-radius:8px;padding:16px;margin:12px 0;box-shadow:0 1px 4px #0001}
    .row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
    button{border:0;border-radius:8px;padding:13px 16px;font-size:16px;font-weight:750;background:#e8edf2;color:#111}
    button.primary{background:#1565c0;color:#fff}
    button.stop{background:#c62828;color:#fff}
    button.warn{background:#f57c00;color:#fff}
    input[type=range]{width:100%}
    .value{font-variant-numeric:tabular-nums;font-size:30px;font-weight:850}
    .muted{color:#667;font-size:14px;line-height:1.45}
    .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
    .metric{background:#f1f4f6;border-radius:8px;padding:10px}
    .metric b{display:block;font-size:18px}
    .ok{color:#087f23}.bad{color:#b71c1c}.boost{color:#ef6c00}
  </style>
</head>
<body>
  <h1>Project Hubless Soft Start</h1>
  <div class="panel">
    <p class="muted">Use this page for the heavy reaction wheel. It commands open-loop angle motion with a slow speed ramp, instead of jumping straight to velocity mode.</p>
    <div class="row">
      <button id="start" class="primary">Start ramp</button>
      <button id="stop" class="stop">Emergency stop</button>
      <button id="reverse" class="warn">Reverse direction</button>
    </div>
    <p id="message" class="muted"></p>
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>Target speed</span>
      <span class="value"><span id="targetText">10</span> rad/s</span>
    </div>
    <input id="target" type="range" min="0" max="80" value="10" step="0.5">
    <div class="row">
      <button data-speed="3">3</button>
      <button data-speed="6">6</button>
      <button data-speed="10">10</button>
      <button data-speed="20">20</button>
      <button data-speed="40">40</button>
      <button data-speed="60">60</button>
    </div>
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>Acceleration ramp</span>
      <span class="value"><span id="accelText">1.0</span> rad/s^2</span>
    </div>
    <input id="accel" type="range" min="0.1" max="12" value="1.0" step="0.1">
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>Run voltage</span>
      <span class="value"><span id="runVoltText">2.5</span> V</span>
    </div>
    <input id="runVoltage" type="range" min="0.4" max="6.0" value="2.5" step="0.1">
    <div class="row" style="justify-content:space-between;margin-top:14px">
      <span>Boost voltage, first 1.8s</span>
      <span class="value"><span id="boostVoltText">4.0</span> V</span>
    </div>
    <input id="boostVoltage" type="range" min="0.4" max="6.0" value="4.0" step="0.1">
  </div>

  <div class="panel grid">
    <div class="metric">State <b id="state">--</b></div>
    <div class="metric">Boost <b id="boost">--</b></div>
    <div class="metric">Current command <b id="current">--</b></div>
    <div class="metric">Target command <b id="targetState">--</b></div>
  </div>

  <script>
    const target = document.querySelector('#target');
    const accel = document.querySelector('#accel');
    const runVoltage = document.querySelector('#runVoltage');
    const boostVoltage = document.querySelector('#boostVoltage');
    const msg = document.querySelector('#message');
    let sign = 1;
    let running = false;

    function signedTarget() { return sign * Number(target.value); }

    function params(action) {
      return new URLSearchParams({
        action,
        target: signedTarget().toFixed(2),
        accel: Number(accel.value).toFixed(2),
        runVoltage: Number(runVoltage.value).toFixed(2),
        boostVoltage: Number(boostVoltage.value).toFixed(2)
      });
    }

    async function send(action) {
      const r = await fetch('/api/control?' + params(action).toString()).catch(()=>null);
      if (!r) {
        msg.textContent = 'Command failed. Check Wi-Fi: ProjectHubless_SoftStart.';
        return null;
      }
      msg.textContent = '';
      return r.json();
    }

    async function poll() {
      const r = await fetch('/api/state').catch(()=>null);
      if (!r) return;
      const s = await r.json();
      document.querySelector('#state').textContent = s.running ? 'RUN' : 'STOP';
      document.querySelector('#state').className = s.running ? 'ok' : 'bad';
      document.querySelector('#boost').textContent = s.boost ? 'BOOST' : 'NORMAL';
      document.querySelector('#boost').className = s.boost ? 'boost' : '';
      document.querySelector('#current').textContent = s.current.toFixed(2) + ' rad/s';
      document.querySelector('#targetState').textContent = s.target.toFixed(2) + ' rad/s';
      document.querySelector('#targetText').textContent = signedTarget().toFixed(1);
      document.querySelector('#accelText').textContent = Number(accel.value).toFixed(1);
      document.querySelector('#runVoltText').textContent = Number(runVoltage.value).toFixed(1);
      document.querySelector('#boostVoltText').textContent = Number(boostVoltage.value).toFixed(1);
    }

    document.querySelector('#start').onclick = async () => { running = true; await send('start'); poll(); };
    document.querySelector('#stop').onclick = async () => { running = false; await send('stop'); poll(); };
    document.querySelector('#reverse').onclick = async () => { sign *= -1; if (running) await send('update'); poll(); };
    document.querySelectorAll('[data-speed]').forEach(b => b.onclick = async () => {
      target.value = b.dataset.speed;
      if (running) await send('update');
      poll();
    });
    target.oninput = async () => { if (running) await send('update'); poll(); };
    accel.oninput = async () => { if (running) await send('update'); poll(); };
    runVoltage.oninput = async () => { if (running) await send('update'); poll(); };
    boostVoltage.oninput = async () => { if (running) await send('update'); poll(); };
    setInterval(() => { if (running) send('keepalive'); poll(); }, 500);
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
  prepareMotor();
  applySettingsFromRequest();
  String action = server.arg("action");

  if (action == "stop") {
    stopMotor("web stop");
  } else {
    if (action == "start") {
      currentSpeed = 0.0f;
      runStartMs = millis();
      boostActive = true;
    }
    running = true;
    lastCommandMs = millis();
    motor.enable();
  }
  server.send(200, "application/json", jsonState());
}

void setupServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/control", handleControl);
  server.begin();
  Serial.print("WiFi AP: ");
  Serial.println(AP_SSID);
  Serial.print("Open: http://");
  Serial.println(WiFi.softAPIP());
}

void handleSerialCommand(String command) {
  command.trim();
  command.toUpperCase();
  if (command == "STOP" || command == "S") {
    stopMotor("serial stop");
  } else if (command == "RUN") {
    prepareMotor();
    running = true;
    currentSpeed = 0.0f;
    runStartMs = millis();
    boostActive = true;
    motor.enable();
    lastCommandMs = millis();
  } else if (command.startsWith("T")) {
    targetSpeed =
        clampFloat(command.substring(1).toFloat(), -SPEED_LIMIT_RAD_S,
                   SPEED_LIMIT_RAD_S);
    lastCommandMs = millis();
  } else if (command == "STATUS") {
    Serial.println(jsonState());
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleSerialCommand(serialLine);
      serialLine = "";
    } else {
      serialLine += c;
    }
  }
}

void updateMotor() {
  uint32_t nowUs = micros();
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  if (lastLoopUs == 0 || dt <= 0.0f || dt > 0.1f) dt = 0.001f;
  lastLoopUs = nowUs;

  if (!ready || !running) return;
  if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotor("command timeout");
    return;
  }

  boostActive = (millis() - runStartMs) < BOOST_TIME_MS;
  motor.voltage_limit = boostActive ? max(runVoltage, boostVoltage) : runVoltage;

  float error = targetSpeed - currentSpeed;
  float maxStep = accelLimit * dt;
  if (fabsf(error) <= maxStep) {
    currentSpeed = targetSpeed;
  } else {
    currentSpeed += (error > 0.0f ? maxStep : -maxStep);
  }

  angleCommand += currentSpeed * dt;
  motor.move(angleCommand);
}

void printTelemetry() {
  if (millis() - lastTelemetryMs < TELEMETRY_PERIOD_MS) return;
  lastTelemetryMs = millis();
  Serial.printf("run=%d boost=%d target=%.2f current=%.2f angle=%.2f vlim=%.2f accel=%.2f\n",
                running ? 1 : 0, boostActive ? 1 : 0, targetSpeed,
                currentSpeed, angleCommand, ready ? motor.voltage_limit : 0.0f,
                accelLimit);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  setupServer();
  Serial.println("Project Hubless wheel soft-start");
}

void loop() {
  server.handleClient();
  readSerialCommands();
  updateMotor();
  printTelemetry();
}
