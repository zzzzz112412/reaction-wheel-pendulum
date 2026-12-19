#include "momentum_web.h"

#include <ArduinoOTA.h>
#include <WebServer.h>
#include <WiFi.h>

namespace web {

Console con;

namespace {
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Snapshot snap;
String outBuf;
SemaphoreHandle_t outLock = nullptr;  // String allocates: a mutex, not a spinlock (created on first use, in setup)
QueueHandle_t cmdQueue = nullptr;
WebServer* server = nullptr;
char ssidBuf[24] = "";

constexpr size_t kOutMax = 1500;
constexpr size_t kCmdLen = 64;

const char kPage[] PROGMEM = R"HTML(<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>MOMENTUM</title><style>
:root{--bg:#0b0d10;--card:#151920;--line:#262c36;--txt:#e6e9ee;--dim:#8a93a0;--A:#00aaff;--B:#ff6e00;--C:#be00ff;--ok:#2bd46a;--bad:#ff3b3b;--brass:#c8963c}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.35 -apple-system,system-ui,sans-serif}
header{display:flex;align-items:center;justify-content:space-between;padding:12px 14px;border-bottom:1px solid var(--line)}
h1{font-size:15px;letter-spacing:.25em;margin:0;color:var(--brass)}#st{font-weight:600}
main{padding:10px;display:grid;gap:10px;max-width:720px;margin:auto}.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:10px}
.row{display:flex;gap:8px;flex-wrap:wrap}button{flex:1;min-width:70px;padding:12px 6px;border-radius:10px;border:1px solid var(--line);background:#1d222b;color:var(--txt);font-size:15px;font-weight:600}
button:active{transform:scale(.97)}.m{border-width:2px}.m.on{color:#000}#mA.on{background:var(--A)}#mB.on{background:var(--B)}#mC.on{background:var(--C)}
#go{background:var(--ok);color:#000}#stop{background:var(--bad);color:#fff}
.kv{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;text-align:center}.kv div{background:#0f1217;border-radius:8px;padding:6px}.kv b{display:block;font-size:18px}.kv span{color:var(--dim);font-size:11px}
canvas{width:100%;height:180px;display:block}pre{margin:0;max-height:140px;overflow:auto;color:var(--dim);font-size:12px;white-space:pre-wrap}
.flags span{font-size:12px;padding:2px 7px;border-radius:9px;background:#0f1217;color:var(--dim)}.flags .y{color:var(--ok)}.flags .n{color:var(--bad)}
input,select{background:#0f1217;color:var(--txt);border:1px solid var(--line);border-radius:8px;padding:9px;font-size:15px}details summary{color:var(--dim);padding:4px 0}
</style></head><body>
<header><h1>MOMENTUM</h1><div id="st">--</div></header><main>
<div class="card"><div class="row"><button class="m" id="mA" onclick="c('MODE A')">A 飞轮</button><button class="m" id="mB" onclick="c('MODE B')">B 小车</button><button class="m" id="mC" onclick="c('MODE C')">C 一起</button></div>
<div class="row" style="margin-top:8px"><button id="go" onclick="c('GO')">GO 起摆</button><button id="stop" onclick="stop()">STOP</button></div>
<div style="color:var(--dim);font-size:11px;margin-top:6px">手机 STOP 是软件停止，不是急停。真要停：拍导轨端（电机那头）的红色蘑菇头急停。电子舱上的金属按钮只是电源开关，不是急停。</div></div>
<div class="card kv"><div><b id="th">-</b><span>倾角 °</span></div><div><b id="x">-</b><span>小车 mm</span></div><div><b id="w">-</b><span>飞轮 rad/s</span></div><div><b id="u">-</b><span>输出</span></div></div>
<div class="card"><canvas id="cv"></canvas><div style="color:var(--dim);font-size:11px"><b style="color:#e6e9ee">—</b> 倾角 ±30° <b style="color:#c8963c">—</b> 小车 ±150 mm <b style="color:#00aaff">—</b> 飞轮 ±90 rad/s · 最近 20 秒</div></div>
<div class="card flags" id="fl"></div>
<div class="card"><details><summary>设置（第一次装好做一次）</summary><div class="row">
<button onclick="c('ZERO')">ZERO 竖直零点</button><button onclick="c('INIT')">INIT 飞轮对齐</button><button onclick="c('HOME')">HOME 回零</button><button onclick="c('CLEAR')">CLEAR 清故障</button></div>
<div class="row" style="margin-top:8px"><button onclick="c('SIGNP')">摆方向</button><button onclick="c('SIGNW')">飞轮方向</button><button onclick="c('SIGNX')">小车方向</button><button onclick="c('PULSE 2')">PULSE 2V</button></div>
<div class="row" style="margin-top:8px"><button onclick="c('RAIL 1')">有导轨</button><button onclick="c('RAIL 0')">没导轨</button><button onclick="c('JOG 20')">JOG +20</button><button onclick="c('JOG -20')">JOG −20</button></div>
<div class="row" style="margin-top:8px"><button onclick="c('UNWOUND')">线已理顺</button><button onclick="c('UI 1')">手势开</button><button onclick="c('UI 0')">手势关</button><button onclick="c('LOOP 1')">演示循环开</button><button onclick="c('LOOP 0')">演示循环关</button></div>
<div class="row" style="margin-top:8px"><button onclick="c('WHEEL 85')">装的是 Ø85 飞轮</button><button onclick="c('WHEEL 100')">装的是 Ø100 飞轮</button></div></details></div>
<div class="card"><details><summary>调参（只在这次开机有效；满意了点“存”）</summary><div class="row">
<select id="k"></select><input id="v" type="number" step="any" style="width:110px"><button onclick="c('SET '+k.value+' '+v.value)">设</button><button onclick="c('GAINS')">看</button><button onclick="c('SAVEGAINS')">存</button><button onclick="c('RESETGAINS')">恢复默认</button></div></details></div>
<div class="card"><div class="row"><input id="cmd" placeholder="命令，例如 STATUS" style="flex:1"><button style="flex:0 0 70px" onclick="c(cmd.value);cmd.value=''">发送</button></div><pre id="log"></pre></div>
</main><script>
const K=['kA0','kA1','kA2','swingAccel','swingVolt','dampCartK','dampWheelK','dampAccel','dampVolt','centerKp','centerKd','catchDeg','tripDeg','wheelVolt','cartAccel','cartSpeed'];
const k=document.getElementById('k');K.forEach(n=>{const o=document.createElement('option');o.text=n;k.add(o)});
const $=i=>document.getElementById(i),N=200,H={t:[],x:[],w:[]};
function say(t){const l=$('log');l.textContent=(l.textContent+t+'\n').slice(-4000);l.scrollTop=1e9}
async function c(q){if(!q)return;try{const r=await fetch('/c?q='+encodeURIComponent(q));if(!r.ok)say('⚠ 命令没被接收（'+r.status+' 忙），再点一次：'+q)}catch(e){say('⚠ 没连上，命令没发出去：'+q)}}
async function stop(){for(let i=0;i<5;i++){try{const ac=new AbortController();setTimeout(()=>ac.abort(),700);const r=await fetch('/stop',{signal:ac.signal});if(r.ok){say('STOP 已送到控制器');return}}catch(e){}}say('⚠ STOP 没送到！拍导轨端的红色蘑菇头急停')}
function plot(){const cv=$('cv'),r=devicePixelRatio||1,W=cv.clientWidth*r,Hh=cv.clientHeight*r;cv.width=W;cv.height=Hh;const g=cv.getContext('2d');
g.strokeStyle='#262c36';g.lineWidth=r;g.beginPath();g.moveTo(0,Hh/2);g.lineTo(W,Hh/2);g.stroke();
[['t',30,'#e6e9ee'],['x',150,'#c8963c'],['w',90,'#00aaff']].forEach(([key,s,col])=>{const a=H[key];g.strokeStyle=col;g.lineWidth=1.6*r;g.beginPath();
a.forEach((v,i)=>{const X=i*W/(N-1),Y=Hh/2-Math.max(-1,Math.min(1,v/s))*Hh/2*0.95;i?g.lineTo(X,Y):g.moveTo(X,Y)});g.stroke()})}
function f(b,y,t){return '<span class="'+(b?'y':'n')+'">'+t+'</span> '}
async function tick(){try{const s=await (await fetch('/s')).json();
['A','B','C'].forEach(m=>$('m'+m).classList.toggle('on',s.mode==m));
$('st').textContent=s.state+(s.state=='FAULT'?' · '+s.fault:'');$('st').style.color=s.state=='FAULT'?'var(--bad)':(s.state=='BALANCE'?'var(--ok)':'var(--txt)');
$('th').textContent=s.th.toFixed(1);$('x').textContent=s.x.toFixed(0);$('w').textContent=s.w.toFixed(0);$('u').textContent=s.mode=='B'?s.a.toFixed(1):s.v.toFixed(1);
$('fl').innerHTML=f(s.zero,1,'零点')+f(s.foc,1,'飞轮对齐')+f(s.rail,1,'导轨')+f(s.homed,1,'已回零')+f(s.mi,1,'−X 限位')+f(s.pl,1,'+X 限位/急停/24V')+f(s.tk,1,'摆线圈数 '+(s.tk?s.tu.toFixed(1):'未确认'))+f(s.ui,1,'手势')+f(s.loop,1,'循环');
const age=Date.now();window.lastOk=age;
const th=((s.th+180)%360+360)%360-180;H.t.push(th);H.x.push(s.x);H.w.push(s.w);for(const q in H)if(H[q].length>N)H[q].shift();plot();
if(s.msg){const l=$('log');l.textContent=(l.textContent+s.msg).slice(-4000);l.scrollTop=1e9}}catch(e){$('st').textContent='连接中…'}
setTimeout(tick,100)}tick();
setInterval(()=>{if(window.lastOk&&Date.now()-window.lastOk>800)$('st').textContent='⚠ 断开：状态不是最新的'},400);
</script></body></html>)HTML";

void sendState() {
  Snapshot s;
  portENTER_CRITICAL(&mux);
  s = snap;
  portEXIT_CRITICAL(&mux);
  String msg = con.take();
  msg.replace("\\", "\\\\");
  msg.replace("\"", "\\\"");
  msg.replace("\n", "\\n");
  msg.replace("\r", "");
  char head[480];
  snprintf(head, sizeof(head),
           "{\"ms\":%lu,\"mode\":\"%c\",\"state\":\"%s\",\"fault\":\"%s\",\"th\":%.2f,\"rate\":%.1f,\"x\":%.1f,"
           "\"xd\":%.3f,\"w\":%.1f,\"v\":%.2f,\"a\":%.2f,\"zero\":%d,\"foc\":%d,\"rail\":%d,\"homed\":%d,\"mi\":%d,"
           "\"pl\":%d,\"tk\":%d,\"tu\":%.2f,\"ui\":%d,\"loop\":%d,\"msg\":\"",
           (unsigned long)s.ms, s.mode, s.state, s.fault, s.thetaDeg, s.rateDps, s.xMm, s.xDot, s.omega, s.volt,
           s.accel, s.zeroOk, s.focOk, s.rail, s.homed, s.minusOk, s.plusOk, s.turnsKnown, s.turns, s.gestures, s.loop);
  server->send(200, "application/json", String(head) + msg + "\"}");
}

volatile bool otaOn = false;
volatile bool otaAllowed = false;  // set by the control loop: idle state, stepper queue empty, wheel off and stopped
volatile bool stopPressed = false;

// Wi-Fi firmware update only while the machine is still (12-19 second review: the old check only looked at
// the state name, not at a running stepper queue or a coasting wheel). Requests at other times are not served.
void serverTask(void*) {
  for (;;) {
    server->handleClient();
    if (otaOn || otaAllowed) ArduinoOTA.handle();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}  // namespace

size_t Console::write(uint8_t c) { return write(&c, 1); }

size_t Console::write(const uint8_t* b, size_t n) {
  Serial.write(b, n);
  if (!outLock) outLock = xSemaphoreCreateMutex();
  if (xSemaphoreTake(outLock, pdMS_TO_TICKS(2)) != pdTRUE) return n;  // never stall the control loop
  outBuf.concat(reinterpret_cast<const char*>(b), n);
  if (outBuf.length() > kOutMax) outBuf.remove(0, outBuf.length() - kOutMax);
  xSemaphoreGive(outLock);
  return n;
}

String Console::take() {
  String s;
  if (!outLock || xSemaphoreTake(outLock, pdMS_TO_TICKS(20)) != pdTRUE) return s;
  s = outBuf;
  outBuf = "";
  xSemaphoreGive(outLock);
  return s;
}

void begin(bool enabled) {
  cmdQueue = xQueueCreate(8, kCmdLen);
  if (!enabled) return;
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(ssidBuf, sizeof(ssidBuf), "MOMENTUM-%02X%02X", mac[4], mac[5]);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssidBuf, "momentum");  // password: momentum
  WiFi.setSleep(false);
  server = new WebServer(80);
  server->on("/", [] { server->send_P(200, "text/html; charset=utf-8", kPage); });
  server->on("/s", sendState);
  server->on("/stop", [] {  // own channel: a full command queue can never hold up a STOP
    stopPressed = true;
    server->send(200, "text/plain", "ok");
  });
  server->on("/c", [] {
    char buf[kCmdLen] = {};
    server->arg("q").toCharArray(buf, kCmdLen);
    const bool ok = xQueueSend(cmdQueue, buf, 0) == pdTRUE;
    server->send(ok ? 200 : 503, "text/plain", ok ? "ok" : "busy");
  });
  server->onNotFound([] { server->send_P(200, "text/html; charset=utf-8", kPage); });  // captive-ish
  server->begin();
  ArduinoOTA.setHostname(ssidBuf);
  ArduinoOTA.setPassword("momentum");
  ArduinoOTA.onStart([] { otaOn = true; con.println("OTA: firmware update started, outputs off."); });
  ArduinoOTA.onEnd([] { con.println("OTA: done, rebooting."); });
  ArduinoOTA.onError([](ota_error_t e) { otaOn = false; con.printf("OTA error %u\n", e); });
  ArduinoOTA.begin();
  xTaskCreatePinnedToCore(serverTask, "web", 6144, nullptr, 1, nullptr, 0);  // core 0, low priority
}

void publish(const Snapshot& s) {
  portENTER_CRITICAL(&mux);
  snap = s;
  portEXIT_CRITICAL(&mux);
}

bool nextCommand(char* buf, size_t len) {
  if (!cmdQueue || len < kCmdLen) return false;
  return xQueueReceive(cmdQueue, buf, 0) == pdTRUE;
}

const char* ssid() { return ssidBuf; }

bool otaBusy() { return otaOn; }

void setOtaAllowed(bool ok) { otaAllowed = ok; }

void flushCommands() {
  char buf[kCmdLen];
  while (cmdQueue && xQueueReceive(cmdQueue, buf, 0) == pdTRUE) {
  }
}

bool takeStop() {
  if (!stopPressed) return false;
  stopPressed = false;
  return true;
}

}  // namespace web
