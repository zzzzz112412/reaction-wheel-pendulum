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
constexpr float VOLTAGE_LIMIT_MIN = 0.3f;
constexpr float VOLTAGE_LIMIT_MAX = 4.0f;
constexpr float DEFAULT_VOLTAGE_LIMIT = 1.2f;
constexpr float MAX_CRAWL_SPEED = 4.0f;
constexpr uint32_t COMMAND_TIMEOUT_MS = 4000;

const char *AP_SSID = "ProjectHubless_MotorDiag";
const char *AP_PASSWORD = "12345678";

BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, MOTOR_ENABLE);
WebServer server(80);

bool ready = false;
bool enabled = false;
float voltageLimit = DEFAULT_VOLTAGE_LIMIT;
float targetAngle = 0.0f;
float crawlSpeed = 0.0f;
uint32_t lastCommandMs = 0;
uint32_t lastLoopUs = 0;

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

void stopMotor(const char *reason) {
  enabled = false;
  crawlSpeed = 0.0f;
  if (ready) {
    motor.move(targetAngle);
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
  driver.voltage_limit = VOLTAGE_LIMIT_MAX;
  driver.init();

  motor.linkDriver(&driver);
  motor.voltage_limit = voltageLimit;
  motor.velocity_limit = MAX_CRAWL_SPEED;
  motor.controller = MotionControlType::angle_openloop;
  motor.init();
  motor.disable();

  ready = true;
  Serial.println("Motor diagnostic ready: open-loop angle crawl mode");
}

String jsonState() {
  String json = "{";
  json += "\"ready\":";
  json += ready ? "true" : "false";
  json += ",\"enabled\":";
  json += enabled ? "true" : "false";
  json += ",\"voltageLimit\":";
  json += String(voltageLimit, 2);
  json += ",\"angle\":";
  json += String(targetAngle, 3);
  json += ",\"speed\":";
  json += String(crawlSpeed, 2);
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
  <title>Motor Diagnostic</title>
  <style>
    :root{font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:#111;background:#f6f7f8}
    body{margin:0;padding:18px;max-width:720px;margin-inline:auto}
    h1{font-size:24px;margin:0 0 14px}
    .panel{background:#fff;border:1px solid #dde3e7;border-radius:8px;padding:16px;margin:12px 0;box-shadow:0 1px 4px #0001}
    .row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
    button{border:0;border-radius:8px;padding:13px 16px;font-size:16px;font-weight:750;background:#e8edf2;color:#111}
    button.primary{background:#1565c0;color:#fff}
    button.stop{background:#c62828;color:#fff}
    button.warn{background:#f57c00;color:#fff}
    input[type=range]{width:100%}
    .value{font-variant-numeric:tabular-nums;font-size:28px;font-weight:850}
    .muted{color:#667;font-size:14px;line-height:1.45}
    .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
    .metric{background:#f1f4f6;border-radius:8px;padding:10px}
    .metric b{display:block;font-size:18px}
    .ok{color:#087f23}.bad{color:#b71c1c}
  </style>
</head>
<body>
  <h1>Project Hubless 电机诊断</h1>

  <div class="panel">
    <p class="muted">这页用于排查“只震不转”。先拆掉或扶稳飞轮，远离手指和导线。先用 1.2V，能连续慢转后再加电压。</p>
    <div class="row">
      <button id="stop" class="stop">急停</button>
      <button id="hold" class="primary">锁定当前位置</button>
      <button id="stepPlus">+10°</button>
      <button id="stepMinus">-10°</button>
    </div>
    <p id="message" class="muted"></p>
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>诊断电压</span>
      <span class="value"><span id="voltText">1.2</span> V</span>
    </div>
    <input id="volt" type="range" min="0.3" max="4.0" value="1.2" step="0.1">
  </div>

  <div class="panel">
    <div class="row" style="justify-content:space-between">
      <span>极慢爬行速度</span>
      <span class="value"><span id="speedText">0.5</span> rad/s</span>
    </div>
    <input id="speed" type="range" min="0.1" max="4.0" value="0.5" step="0.1">
    <div class="row">
      <button id="cw" class="primary">顺时针爬行</button>
      <button id="ccw" class="primary">逆时针爬行</button>
      <button id="kick" class="warn">短促启动 0.8s</button>
    </div>
  </div>

  <div class="panel grid">
    <div class="metric">状态 <b id="enabled">--</b></div>
    <div class="metric">角度命令 <b id="angle">--</b></div>
    <div class="metric">速度命令 <b id="cmd">--</b></div>
    <div class="metric">超时计数 <b id="timeout">--</b></div>
  </div>

  <script>
    const volt = document.querySelector('#volt');
    const speed = document.querySelector('#speed');
    const msg = document.querySelector('#message');
    let running = false;

    async function send(params) {
      params.voltage = Number(volt.value).toFixed(2);
      const q = new URLSearchParams(params);
      const r = await fetch('/api/control?' + q.toString()).catch(()=>null);
      if (!r) {
        msg.textContent = '命令发送失败：确认还连着 ProjectHubless_MotorDiag。';
        return null;
      }
      msg.textContent = '';
      return r.json();
    }

    async function poll() {
      const r = await fetch('/api/state').catch(()=>null);
      if (!r) return;
      const s = await r.json();
      document.querySelector('#enabled').textContent = s.enabled ? 'RUN' : 'STOP';
      document.querySelector('#enabled').className = s.enabled ? 'ok' : 'bad';
      document.querySelector('#angle').textContent = s.angle.toFixed(2) + ' rad';
      document.querySelector('#cmd').textContent = s.speed.toFixed(2) + ' rad/s';
      document.querySelector('#timeout').textContent = s.timeoutMs + ' ms';
      document.querySelector('#voltText').textContent = Number(volt.value).toFixed(1);
      document.querySelector('#speedText').textContent = Number(speed.value).toFixed(1);
    }

    document.querySelector('#stop').onclick = async () => { running=false; await send({action:'stop'}); poll(); };
    document.querySelector('#hold').onclick = async () => { running=true; await send({action:'hold'}); poll(); };
    document.querySelector('#stepPlus').onclick = async () => { running=true; await send({action:'step', delta:'0.1745'}); poll(); };
    document.querySelector('#stepMinus').onclick = async () => { running=true; await send({action:'step', delta:'-0.1745'}); poll(); };
    document.querySelector('#cw').onclick = async () => { running=true; await send({action:'crawl', speed:Number(speed.value).toFixed(2)}); poll(); };
    document.querySelector('#ccw').onclick = async () => { running=true; await send({action:'crawl', speed:(-Number(speed.value)).toFixed(2)}); poll(); };
    document.querySelector('#kick').onclick = async () => {
      running=true;
      await send({action:'kick', speed:Number(speed.value).toFixed(2)});
      poll();
      setTimeout(async () => {
        running=false;
        await send({action:'stop'});
        poll();
      }, 800);
    };
    volt.oninput = async () => { if (running) await send({action:'update'}); poll(); };
    speed.oninput = poll;
    setInterval(() => { if (running) send({action:'keepalive'}); poll(); }, 500);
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
  if (server.hasArg("voltage")) {
    voltageLimit = clampFloat(server.arg("voltage").toFloat(), VOLTAGE_LIMIT_MIN,
                              VOLTAGE_LIMIT_MAX);
    motor.voltage_limit = voltageLimit;
  }

  const String action = server.arg("action");
  if (action == "stop") {
    stopMotor("web stop");
  } else {
    enabled = true;
    motor.enable();
    lastCommandMs = millis();
    if (action == "hold") {
      crawlSpeed = 0.0f;
    } else if (action == "step" && server.hasArg("delta")) {
      crawlSpeed = 0.0f;
      targetAngle += server.arg("delta").toFloat();
    } else if (action == "crawl" && server.hasArg("speed")) {
      crawlSpeed =
          clampFloat(server.arg("speed").toFloat(), -MAX_CRAWL_SPEED,
                     MAX_CRAWL_SPEED);
    } else if (action == "kick" && server.hasArg("speed")) {
      crawlSpeed =
          clampFloat(server.arg("speed").toFloat(), -MAX_CRAWL_SPEED,
                     MAX_CRAWL_SPEED);
      motor.voltage_limit = min(4.0f, max(voltageLimit, 3.0f));
    }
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

void setup() {
  Serial.begin(115200);
  delay(800);
  setupServer();
  Serial.println("Project Hubless motor diagnostic");
}

void loop() {
  server.handleClient();

  const uint32_t nowUs = micros();
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  if (lastLoopUs == 0 || dt <= 0.0f || dt > 0.1f) dt = 0.001f;
  lastLoopUs = nowUs;

  if (!ready || !enabled) return;
  if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotor("command timeout");
    return;
  }

  targetAngle += crawlSpeed * dt;
  motor.move(targetAngle);

  if (motor.voltage_limit != voltageLimit && crawlSpeed == 0.0f) {
    motor.voltage_limit = voltageLimit;
  }
}
