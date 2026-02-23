#include <WiFi.h>
#include <WebServer.h>
#include <HardwareSerial.h>

// ===== WiFi AP (dashboard) =====
const char* WIFI_SSID = "MASTER";
const char* WIFI_PASS = "12345678";
WebServer server(80);

// ===== RS485 / MODBUS (Sensor 2 local no master) =====
static const int RX2_PIN = 16;
static const int TX2_PIN = 17;
static const int DE_RE   = 4;

static const uint32_t BAUD_MODBUS = 9600;
static const uint8_t  SLAVE_ID_SENSOR2 = 2; // se o sensor2 for ID=2. Se for outro, altere.

HardwareSerial RS485(2);

// ===== LoRa E32 (UART1) =====
static const int LORA_RX = 27;
static const int LORA_TX = 26;
static const uint32_t BAUD_LORA = 9600;
HardwareSerial LORA(1);

// ===== CRC16 Modbus RTU =====
uint16_t crc16(const uint8_t* buf, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}
uint16_t addrFromReg(uint16_t reg1Based) { return reg1Based - 1; }
float tdsFloat(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
  union { float f; uint8_t b[4]; } u;
  u.b[3] = b2; u.b[2] = b3; u.b[1] = b0; u.b[0] = b1;
  return u.f;
}

bool read03(uint8_t slaveId, uint16_t startAddr, uint16_t qty, uint8_t* resp, uint16_t maxLen, uint16_t& len) {
  uint8_t req[8];
  req[0] = slaveId;
  req[1] = 0x03;
  req[2] = startAddr >> 8;
  req[3] = startAddr & 0xFF;
  req[4] = qty >> 8;
  req[5] = qty & 0xFF;
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;

  while (RS485.available()) RS485.read();

  digitalWrite(DE_RE, HIGH);
  RS485.write(req, sizeof(req));
  RS485.flush();
  digitalWrite(DE_RE, LOW);

  len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 500) {
    while (RS485.available()) {
      if (len < maxLen) resp[len++] = RS485.read();
      else (void)RS485.read();
      t0 = millis();
    }
  }

  if (len < 5) return false;
  if (resp[0] != slaveId) return false;
  if (resp[1] & 0x80) return false;
  if (resp[1] != 0x03) return false;

  uint16_t crcRx = ((uint16_t)resp[len - 1] << 8) | resp[len - 2];
  return crcRx == crc16(resp, len - 2);
}

bool readU16(uint8_t slaveId, uint16_t reg1Based, uint16_t &out) {
  uint8_t resp[16]; uint16_t len;
  if (!read03(slaveId, addrFromReg(reg1Based), 1, resp, sizeof(resp), len)) return false;
  if (len < 7 || resp[2] < 2) return false;
  out = ((uint16_t)resp[3] << 8) | resp[4];
  return true;
}

bool readFloat2Regs(uint8_t slaveId, uint16_t regStart1Based, float &out) {
  uint8_t resp[16]; uint16_t len;
  if (!read03(slaveId, addrFromReg(regStart1Based), 2, resp, sizeof(resp), len)) return false;
  if (len < 9 || resp[2] < 4) return false;
  out = tdsFloat(resp[3], resp[4], resp[5], resp[6]);
  return true;
}

struct MeterData {
  bool valid=false;
  uint32_t lastMs=0;
  float flow=0, vel=0;
  uint16_t err=0, up=0, dn=0;
  uint8_t step=0, q=0;
};

MeterData s1;  // recebido por LoRa
MeterData s2;  // lido local no master

// parse CSV: node,flow,vel,err,step,q,up,dn
void applyLineCSV(const String& line) {
  int idx[8]; int c = 0;
  idx[c++] = -1;
  for (int i=0; i<line.length() && c<8; i++) if (line[i]==',') idx[c++] = i;
  if (c < 8) return;

  auto field = [&](int n)->String {
    int a = idx[n] + 1;
    int b = (n == 7) ? line.length() : idx[n+1];
    return line.substring(a, b);
  };

  int node = field(0).toInt();
  if (node != 1) return;

  s1.flow = field(1).toFloat();
  s1.vel  = field(2).toFloat();
  s1.err  = (uint16_t)field(3).toInt();
  s1.step = (uint8_t)field(4).toInt();
  s1.q    = (uint8_t)field(5).toInt();
  s1.up   = (uint16_t)field(6).toInt();
  s1.dn   = (uint16_t)field(7).toInt();
  s1.valid = true;
  s1.lastMs = millis();
}

void readSensor2Local() {
  float flow=0, vel=0;
  uint16_t err=0, stepq=0, up=0, dn=0;

  bool okFlow = readFloat2Regs(SLAVE_ID_SENSOR2, 1, flow);
  bool okVel  = readFloat2Regs(SLAVE_ID_SENSOR2, 5, vel);
  bool okErr  = readU16(SLAVE_ID_SENSOR2, 72, err);
  bool okSQ   = readU16(SLAVE_ID_SENSOR2, 92, stepq);
  bool okUp   = readU16(SLAVE_ID_SENSOR2, 93, up);
  bool okDn   = readU16(SLAVE_ID_SENSOR2, 94, dn);

  s2.flow = okFlow ? flow : 0;
  s2.vel  = okVel  ? vel  : 0;
  s2.err  = okErr  ? err  : 0;
  s2.step = okSQ ? (uint8_t)((stepq >> 8) & 0xFF) : 0;
  s2.q    = okSQ ? (uint8_t)(stepq & 0xFF) : 0;
  s2.up   = okUp ? up : 0;
  s2.dn   = okDn ? dn : 0;
  s2.valid = okFlow || okVel || okErr || okSQ || okUp || okDn;
  s2.lastMs = millis();
}

void handleApi() {
  auto pack = [&](const MeterData& d)->String {
    String j="{";
    j += "\"ok\":" + String(d.valid ? "true":"false") + ",";
    j += "\"age_ms\":" + String(d.valid ? (millis()-d.lastMs) : 0) + ",";
    j += "\"flow\":" + String(d.flow,6) + ",";
    j += "\"vel\":" + String(d.vel,6) + ",";
    j += "\"err\":" + String(d.err) + ",";
    j += "\"step\":" + String(d.step) + ",";
    j += "\"q\":" + String(d.q) + ",";
    j += "\"up\":" + String(d.up) + ",";
    j += "\"dn\":" + String(d.dn);
    j += "}";
    return j;
  };

  String json="{";
  json += "\"s1\":" + pack(s1) + ",";
  json += "\"s2\":" + pack(s2);
  json += "}";
  server.send(200, "application/json", json);
}

void handleRoot() {
  const char* page = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8"/>
  <meta name="viewport" content="width=device-width,initial-scale=1"/>
  <title>Master</title>
  <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
  <style>
    :root{--bg:#0b1220;--card:#111b2e;--text:#e8eefc;--muted:#9bb0d0;--s1:#56a3ff;--s2:#2ee59d;}
    body{margin:0;font-family:system-ui,Segoe UI,Roboto,Arial;background:linear-gradient(180deg,#070c16,var(--bg));color:var(--text);}
    .wrap{max-width:1100px;margin:0 auto;padding:14px;}
    .title{font-size:20px;font-weight:700;}
    .sub{color:var(--muted);font-size:13px;margin-top:4px;}
    .grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;margin-top:12px;}
    @media(max-width:900px){.grid{grid-template-columns:repeat(2,minmax(0,1fr));}}
    .card{background:rgba(17,27,46,.92);border:1px solid rgba(255,255,255,.08);border-radius:14px;padding:12px;box-shadow:0 12px 30px rgba(0,0,0,.25);}
    .k{color:var(--muted);font-size:12px;}
    .v{font-size:18px;font-weight:700;margin-top:4px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
    .charts{display:grid;grid-template-columns:1fr;gap:10px;margin-top:10px;}
    canvas{width:100%;height:360px;}
    .row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
    .pill{padding:3px 10px;border-radius:999px;border:1px solid rgba(255,255,255,.12);font-size:12px;color:var(--muted)}
    .dot{display:inline-block;width:10px;height:10px;border-radius:50%;}
  </style>
</head>
<body>
<div class="wrap">
  <div class="title">Dashboard Master</div>
  <div class="sub">Sensor 1 via LoRa • Sensor 2 local • Atualiza a cada 1s</div>

  <div class="row" style="margin-top:10px">
    <span class="pill"><span class="dot" style="background:var(--s1)"></span> Sensor 1</span>
    <span class="pill"><span class="dot" style="background:var(--s2)"></span> Sensor 2</span>
  </div>

  <div class="grid">
    <div class="card"><div class="k">S1 Flow</div><div id="s1_flow" class="v">--</div></div>
    <div class="card"><div class="k">S2 Flow</div><div id="s2_flow" class="v">--</div></div>
    <div class="card"><div class="k">S1 Vel</div><div id="s1_vel" class="v">--</div></div>
    <div class="card"><div class="k">S2 Vel</div><div id="s2_vel" class="v">--</div></div>

    <div class="card"><div class="k">S1 Q</div><div id="s1_q" class="v">--</div></div>
    <div class="card"><div class="k">S2 Q</div><div id="s2_q" class="v">--</div></div>
    <div class="card"><div class="k">S1 Age (ms)</div><div id="s1_age" class="v">--</div></div>
    <div class="card"><div class="k">S2 Age (ms)</div><div id="s2_age" class="v">--</div></div>
  </div>

  <div class="charts">
    <div class="card">
      <div class="k">Flow (m³/h) — S1 vs S2</div>
      <canvas id="cFlow"></canvas>
    </div>
    <div class="card">
      <div class="k">Velocity (m/s) — S1 vs S2</div>
      <canvas id="cVel"></canvas>
    </div>
    <div class="card">
      <div class="k">Q — S1 vs S2</div>
      <canvas id="cQ"></canvas>
    </div>
  </div>
</div>

<script>
const MAX = 120;
const labels = [];
const s1_flow=[], s2_flow=[], s1_vel=[], s2_vel=[], s1_q=[], s2_q=[];

function push(label, a,b,c,d,e,f){
  labels.push(label);
  s1_flow.push(a); s2_flow.push(b);
  s1_vel.push(c);  s2_vel.push(d);
  s1_q.push(e);    s2_q.push(f);
  if(labels.length>MAX){
    labels.shift();
    s1_flow.shift(); s2_flow.shift();
    s1_vel.shift();  s2_vel.shift();
    s1_q.shift();    s2_q.shift();
  }
}

const baseOpts = {
  responsive:true,
  maintainAspectRatio:false,
  animation:false,
  interaction:{mode:'index', intersect:false},
  plugins:{legend:{labels:{color:'#e8eefc'}}},
  scales:{
    x:{ticks:{color:'#9bb0d0'}, grid:{color:'rgba(255,255,255,.06)'}},
    y:{ticks:{color:'#9bb0d0'}, grid:{color:'rgba(255,255,255,.06)'}}
  }
};

function mkChart(canvasId, label1, data1, color1, label2, data2, color2){
  const ctx=document.getElementById(canvasId);
  return new Chart(ctx,{
    type:'line',
    data:{labels, datasets:[
      {label:label1, data:data1, borderColor:color1, backgroundColor:color1+'22', tension:.25, pointRadius:0},
      {label:label2, data:data2, borderColor:color2, backgroundColor:color2+'22', tension:.25, pointRadius:0},
    ]},
    options:baseOpts
  });
}

const chartFlow = mkChart('cFlow','S1',s1_flow,'#56a3ff','S2',s2_flow,'#2ee59d');
const chartVel  = mkChart('cVel', 'S1',s1_vel, '#56a3ff','S2',s2_vel, '#2ee59d');
const chartQ    = mkChart('cQ',   'S1',s1_q,   '#56a3ff','S2',s2_q,   '#2ee59d');

function setText(id, v){ document.getElementById(id).textContent = v; }
function nowLabel(){ return new Date().toLocaleTimeString(); }

async function tick(){
  const j = await (await fetch('/api', {cache:'no-store'})).json();
  // cards
  setText('s1_flow', Number(j.s1.flow).toFixed(6));
  setText('s2_flow', Number(j.s2.flow).toFixed(6));
  setText('s1_vel',  Number(j.s1.vel).toFixed(6));
  setText('s2_vel',  Number(j.s2.vel).toFixed(6));
  setText('s1_q',    j.s1.q);
  setText('s2_q',    j.s2.q);
  setText('s1_age',  j.s1.age_ms);
  setText('s2_age',  j.s2.age_ms);

  // charts
  push(nowLabel(),
    Number(j.s1.flow), Number(j.s2.flow),
    Number(j.s1.vel),  Number(j.s2.vel),
    Number(j.s1.q),    Number(j.s2.q)
  );

  chartFlow.update('none');
  chartVel.update('none');
  chartQ.update('none');
}
setInterval(()=>tick().catch(()=>{}), 1000);
tick().catch(()=>{});
</script>
</body>
</html>
)HTML";
  server.send(200, "text/html", page);
}


void setup() {
  Serial.begin(115200);

  pinMode(DE_RE, OUTPUT);
  digitalWrite(DE_RE, LOW);
  RS485.begin(BAUD_MODBUS, SERIAL_8N1, RX2_PIN, TX2_PIN);

  // E32 em modo normal/transparente (M0=0/M1=0 no hardware) [file:105]
  LORA.begin(BAUD_LORA, SERIAL_8N1, LORA_RX, LORA_TX);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);

  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.begin();

  Serial.println("Abra: http://192.168.4.1/");
}

void loop() {
  // 1) Recebe LoRa do Node1
  static String line;
  while (LORA.available()) {
    char c = (char)LORA.read();
    if (c == '\n') { applyLineCSV(line); line = ""; }
    else if (c != '\r') line += c;
  }

  // 2) Lê Sensor2 local
  static uint32_t t = 0;
  if (millis() - t >= 1000) {
    t = millis();
    readSensor2Local();
  }

  server.handleClient();
}
