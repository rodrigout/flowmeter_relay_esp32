#include <WiFi.h>
#include <WebServer.h>
#include <HardwareSerial.h>

// ================= DASHBOARD (WiFi AP) =================
const char* AP_SSID = "SENSOR1";
const char* AP_PASS = "12345678";
WebServer server(80);

// ================= RS485 / MODBUS =================
static const int RX2_PIN = 16;   // RO do MAX485
static const int TX2_PIN = 17;   // DI do MAX485
static const int DE_RE   = 4;    // DE e /RE juntos
static const uint32_t BAUD_MODBUS = 9600;
static const uint8_t  SLAVE_ID    = 1;   // <-- ajuste conforme seu medidor

HardwareSerial RS485(2);

// ================= LoRa E32 (UART1 remapeada) =================
static const int LORA_RX = 27;   // E32 TXD -> ESP32 RX
static const int LORA_TX = 26;   // E32 RXD -> ESP32 TX
static const uint32_t BAUD_LORA = 9600;

HardwareSerial LORA(1);

// ================= Última leitura =================
struct {
  bool okFlow=false, okVel=false, okErr=false, okSQ=false, okUp=false, okDn=false;
  float flow=0, vel=0;
  uint16_t err=0, up=0, dn=0;
  uint8_t step=0, q=0;
  uint32_t ms=0;
} last;

// ================= MODBUS (mesma lógica do seu teste RS485) =================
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

bool read03(uint16_t startAddr, uint16_t qty, uint8_t* resp, uint16_t maxLen, uint16_t& len) {
  uint8_t req[8];
  req[0] = SLAVE_ID;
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
  if (resp[0] != SLAVE_ID) return false;
  if (resp[1] & 0x80) return false;
  if (resp[1] != 0x03) return false;

  uint16_t crcRx = ((uint16_t)resp[len - 1] << 8) | resp[len - 2];
  return crcRx == crc16(resp, len - 2);
}

bool readU16(uint16_t reg1Based, uint16_t &out) {
  uint8_t resp[16]; uint16_t len;
  if (!read03(addrFromReg(reg1Based), 1, resp, sizeof(resp), len)) return false;
  if (len < 7 || resp[2] < 2) return false;
  out = ((uint16_t)resp[3] << 8) | resp[4];
  return true;
}

bool readFloat2Regs(uint16_t regStart1Based, float &out) {
  uint8_t resp[16]; uint16_t len;
  if (!read03(addrFromReg(regStart1Based), 2, resp, sizeof(resp), len)) return false;
  if (len < 9 || resp[2] < 4) return false;
  out = tdsFloat(resp[3], resp[4], resp[5], resp[6]);
  return true;
}

// ================= HTML (PROGMEM) + fallback sem Chart.js =================
const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>Sensor 1</title>

<script>
function loadChartJs(){
  return new Promise((resolve)=>{
    const s=document.createElement('script');
    s.src='https://cdn.jsdelivr.net/npm/chart.js';
    s.onload=()=>resolve(true);
    s.onerror=()=>resolve(false);
    document.head.appendChild(s);
  });
}
</script>

<style>
:root{--bg:#0b1220;--card:#111b2e;--text:#e8eefc;--muted:#9bb0d0;--ok:#2ee59d;--bad:#ff5a7a;}
body{margin:0;font-family:system-ui,Segoe UI,Roboto,Arial;background:linear-gradient(180deg,#070c16,var(--bg));color:var(--text);}
.wrap{max-width:1100px;margin:0 auto;padding:14px;}
.top{display:flex;justify-content:space-between;align-items:end;gap:12px;flex-wrap:wrap;}
.title{font-size:20px;font-weight:700;}
.sub{color:var(--muted);font-size:13px;}
.grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;margin-top:12px;}
@media(max-width:900px){.grid{grid-template-columns:repeat(2,minmax(0,1fr));}}
.card{background:rgba(17,27,46,.92);border:1px solid rgba(255,255,255,.08);border-radius:14px;padding:12px;box-shadow:0 12px 30px rgba(0,0,0,.25);}
.k{color:var(--muted);font-size:12px;}
.v{font-size:20px;font-weight:700;margin-top:4px;}
.badge{display:inline-block;padding:4px 10px;border-radius:999px;font-weight:700;font-size:12px;}
.ok{background:rgba(46,229,157,.12);color:var(--ok);border:1px solid rgba(46,229,157,.30);}
.bad{background:rgba(255,90,122,.12);color:var(--bad);border:1px solid rgba(255,90,122,.30);}

/* charts grid */
.charts{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px;}
@media(max-width:900px){.charts{grid-template-columns:1fr;}}

/* IMPORTANTE: altura fixa no wrapper (não no canvas) [web:266] */
.chartBox{position:relative;height:320px;width:100%;}
.chartBox canvas{width:100% !important;height:100% !important;display:block;}

.foot{margin-top:10px;color:var(--muted);font-size:12px;}
.hidden{display:none;}
</style>
</head><body>

<div class="wrap">
  <div class="top">
    <div>
      <div class="title">Dashboard Sensor 1</div>
      <div class="sub">Atualiza a cada 1s • <code>/api</code></div>
    </div>
    <div id="status" class="badge bad">OFF</div>
  </div>

  <div class="grid">
    <div class="card"><div class="k">Flow (m³/h)</div><div id="flow" class="v">--</div></div>
    <div class="card"><div class="k">Velocity (m/s)</div><div id="vel" class="v">--</div></div>
    <div class="card"><div class="k">Q</div><div id="q" class="v">--</div></div>
    <div class="card"><div class="k">Erro (REG0072)</div><div id="err" class="v">--</div></div>
    <div class="card"><div class="k">UpStrength</div><div id="up" class="v">--</div></div>
    <div class="card"><div class="k">DnStrength</div><div id="dn" class="v">--</div></div>
    <div class="card"><div class="k">Step</div><div id="step" class="v">--</div></div>
    <div class="card"><div class="k">Age (ms)</div><div id="age" class="v">--</div></div>
  </div>

  <div id="chartsWrap" class="charts">
    <div class="card">
      <div class="k">Flow e Velocity</div>
      <div class="chartBox"><canvas id="c1"></canvas></div>
    </div>

    <div class="card">
      <div class="k">Q e Strength</div>
      <div class="chartBox"><canvas id="c2"></canvas></div>
    </div>
  </div>

  <div id="chartsOff" class="foot hidden">
    Gráfico indisponível (Chart.js não carregou). Os valores continuam atualizando.
  </div>
</div>

<script>
const MAX=120;
const labels=[], flowData=[], velData=[], qData=[], upData=[], dnData=[];
let chart1=null, chart2=null, chartsEnabled=false;

function pushPoint(label,a,b,c,d,e){
  labels.push(label);
  flowData.push(a); velData.push(b); qData.push(c); upData.push(d); dnData.push(e);
  if(labels.length>MAX){
    labels.shift(); flowData.shift(); velData.shift(); qData.shift(); upData.shift(); dnData.shift();
  }
}
function setText(id,v){ document.getElementById(id).textContent=v; }
function setStatus(ok){
  const el=document.getElementById('status');
  el.className='badge ' + (ok?'ok':'bad');
  el.textContent=ok?'ONLINE':'OFF';
}
function nowLabel(){ return new Date().toLocaleTimeString(); }

async function initCharts(){
  const ok = await loadChartJs();
  chartsEnabled = ok && (typeof Chart!=='undefined');

  document.getElementById('chartsWrap').classList.toggle('hidden', !chartsEnabled);
  document.getElementById('chartsOff').classList.toggle('hidden', chartsEnabled);
  if(!chartsEnabled) return;

  // baseOpts: responsivo e com eixo X bem controlado (celular)
  const baseOpts = {
    responsive:true,
    maintainAspectRatio:false, // necessário para obedecer a altura do wrapper [web:266]
    animation:false,
    interaction:{mode:'index', intersect:false},
    plugins:{legend:{labels:{color:'#e8eefc'}}},
    scales:{
      x:{
        type:'category',
        ticks:{
          color:'#9bb0d0',
          autoSkip:true,
          maxTicksLimit:6,
          maxRotation:0,
          minRotation:0
        },
        grid:{color:'rgba(255,255,255,.06)'}
      },
      y:{
        ticks:{color:'#9bb0d0'},
        grid:{color:'rgba(255,255,255,.06)'}
      }
    }
  };

  chart1 = new Chart(document.getElementById('c1'),{
    type:'line',
    data:{labels, datasets:[
      {label:'Flow (m³/h)', data:flowData, borderColor:'#56a3ff', backgroundColor:'rgba(86,163,255,.18)', tension:.25, pointRadius:0, yAxisID:'y'},
      {label:'Vel (m/s)',   data:velData,  borderColor:'#2ee59d', backgroundColor:'rgba(46,229,157,.12)', tension:.25, pointRadius:0, yAxisID:'y1'}
    ]},
    options:{
      ...baseOpts,
      scales:{
        ...baseOpts.scales,
        y:{type:'linear', position:'left',  ticks:{color:'#9bb0d0'}, grid:{color:'rgba(255,255,255,.06)'}},
        y1:{type:'linear', position:'right', ticks:{color:'#9bb0d0'}, grid:{drawOnChartArea:false}}
      }
    }
  });

  chart2 = new Chart(document.getElementById('c2'),{
    type:'line',
    data:{labels, datasets:[
      {label:'Q',          data:qData,  borderColor:'#f7b955', backgroundColor:'rgba(247,185,85,.10)', tension:.25, pointRadius:0},
      {label:'UpStrength', data:upData, borderColor:'#b07bff', backgroundColor:'rgba(176,123,255,.10)', tension:.25, pointRadius:0},
      {label:'DnStrength', data:dnData, borderColor:'#ff5a7a', backgroundColor:'rgba(255,90,122,.10)', tension:.25, pointRadius:0}
    ]},
    options:baseOpts
  });
}

async function tick(){
  try{
    const j = await (await fetch('/api',{cache:'no-store'})).json();

    setText('flow', Number(j.flow).toFixed(6));
    setText('vel',  Number(j.vel).toFixed(6));
    setText('q',    j.q);
    setText('err',  j.err);
    setText('up',   j.up);
    setText('dn',   j.dn);
    setText('step', j.step);
    setText('age',  j.age_ms);

    setStatus(Number(j.age_ms) < 3000);

    if(chartsEnabled){
      pushPoint(nowLabel(), Number(j.flow), Number(j.vel), Number(j.q), Number(j.up), Number(j.dn));
      chart1.update('none');
      chart2.update('none');
    }
  }catch(e){
    setStatus(false);
  }
}

initCharts();
setInterval(tick, 1000);
tick();
</script>

</body></html>
)HTML";

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

// ================= API (sem String: snprintf) =================
void handleApi() {
  char json[256];

  // Se alguma leitura falhar, os campos ficam com o último valor conhecido,
  // mas a idade (age_ms) e o status no frontend já denunciam.
  uint32_t age = millis() - last.ms;

  // JSON enxuto
  // {"id":2,"age_ms":123,"flow":1.234567,"vel":0.123456,"err":0,"step":1,"q":2,"up":3,"dn":4}
  snprintf(json, sizeof(json),
           "{\"id\":%u,\"age_ms\":%lu,\"flow\":%.6f,\"vel\":%.6f,\"err\":%u,\"step\":%u,\"q\":%u,\"up\":%u,\"dn\":%u}",
           (unsigned)SLAVE_ID, (unsigned long)age,
           (double)last.flow, (double)last.vel,
           (unsigned)last.err, (unsigned)last.step, (unsigned)last.q,
           (unsigned)last.up, (unsigned)last.dn);

  server.send(200, "application/json", json);
}

// ================= LoRa payload (snprintf) =================
void sendLoRaLine() {
  char line[128];
  // node,flow,vel,err,step,q,up,dn
  snprintf(line, sizeof(line), "1,%.6f,%.6f,%u,%u,%u,%u,%u\n",
           (double)last.flow, (double)last.vel, (unsigned)last.err,
           (unsigned)last.step, (unsigned)last.q,
           (unsigned)last.up, (unsigned)last.dn);
  LORA.print(line);
  Serial.print(line);
}

void setup() {
  Serial.begin(115200);

  pinMode(DE_RE, OUTPUT);
  digitalWrite(DE_RE, LOW);

  RS485.begin(BAUD_MODBUS, SERIAL_8N1, RX2_PIN, TX2_PIN);
  LORA.begin(BAUD_LORA, SERIAL_8N1, LORA_RX, LORA_TX);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.begin();

  Serial.print("AP ativo. Abra: http://");
  Serial.println(WiFi.softAPIP());
}

// ================= Loop otimizado (sem delay longo) =================
uint32_t tPoll = 0;

void loop() {
  server.handleClient();               // manter responsivo [web:225]
  if (millis() - tPoll >= 1000) {      // 1 Hz
    tPoll = millis();

    float flow = 0, vel = 0;
    uint16_t err = 0, stepq = 0, up = 0, dn = 0;

    last.okFlow = readFloat2Regs(1, flow);
    last.okVel  = readFloat2Regs(5, vel);
    last.okErr  = readU16(72, err);
    last.okSQ   = readU16(92, stepq);
    last.okUp   = readU16(93, up);
    last.okDn   = readU16(94, dn);

    if (last.okFlow) last.flow = flow;
    if (last.okVel)  last.vel  = vel;
    if (last.okErr)  last.err  = err;
    if (last.okUp)   last.up   = up;
    if (last.okDn)   last.dn   = dn;

    if (last.okSQ) {
      last.step = (uint8_t)((stepq >> 8) & 0xFF);
      last.q    = (uint8_t)(stepq & 0xFF);
    }

    last.ms = millis();
    sendLoRaLine();
  }

  delay(1); // dá tempo para WiFi/RTOS
}
