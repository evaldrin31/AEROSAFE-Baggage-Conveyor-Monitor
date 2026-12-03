// AEROSAFE - baggage conveyor monitoring + fault detection (ESP32)
// State design pattern:
//   IDLE --Start--> READY (motor off, waiting for a bag at entry IR)
//   READY --bag at entry IR--> CONVEYING (motor on, 5 s timer)
//   CONVEYING --bag at exit IR within 5 s--> CLEARING (motor runs a bit more to push it off) --> READY
//   CONVEYING --5 s over, no exit--> BAGGAGE_STUCK (motor stops at once, alarm on laptop) --Reset--> READY
//   any state --Emergency stop--> BAGGAGE_STUCK (operator)
// Dashboard: ESP32 joins the hotspot below; open the IP shown in Serial Monitor (or http://aerosafe.local)
// Serial (115200): s=start p=stop x=emergency r=reset t=relay test i=status

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

// ---- pins ----
#define IR_ENTRY 32
#define IR_EXIT  33
#define LED_GRN  27
#define LED_RED  26
#define RELAY    13

#define RELAY_ACTIVE_LOW true   // low-level trigger relay. If motor runs in IDLE, make this false
#define IR_ACTIVE_LOW    true   // IR modules give LOW when an object is in front

const char *WIFI_SSID = "YOUR_WIFI_NAME";      // phone hotspot (must be 2.4 GHz)
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char *AP_SSID = "AEROSAFE";          // backup network if hotspot not found
const char *AP_PASS = "aerosafe123";

const unsigned long TRANSIT_LIMIT = 5000;  // bag must reach exit IR within 5 s of entry IR, else STUCK
const unsigned long CLEAR_TIME    = 800;   // after exit IR sees the bag, keep belt running this long to push it off
const unsigned long ENTRY_CONFIRM = 80;    // entry IR must stay blocked this long to count as a bag
const unsigned long EXIT_CONFIRM  = 250;   // exit IR must stay blocked this long to count (filters flicker)
const unsigned long MIN_TRANSIT   = 300;   // ignore exit triggers sooner than this after entry
const unsigned long GLITCH_WINDOW = 400;   // exit blocks starting within 0.4 s of hand leaving entry = false trigger, ignored

WebServer server(80);

// ---- hardware helpers ----
bool motorOn = false;
void motor(bool on) { motorOn = on; digitalWrite(RELAY, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW); }
bool irBlocked(int pin) { return digitalRead(pin) == (IR_ACTIVE_LOW ? LOW : HIGH); }
void leds(bool g, bool r) { digitalWrite(LED_GRN, g); digitalWrite(LED_RED, r); }

struct Sensor {
  int pin; unsigned long confirm; bool state = false, lastRaw = false, rose = false;
  unsigned long changedAt = 0, blockedAt = 0, clearedAt = 0;   // raw times when it last became blocked / clear
  void update(unsigned long now) {
    rose = false;
    bool raw = irBlocked(pin);
    if (raw != lastRaw) { lastRaw = raw; changedAt = now; }
    // blocked must hold for 'confirm' ms; clearing needs only a short settle
    unsigned long need = raw ? confirm : 60;
    if (now - changedAt > need && raw != state) {
      state = raw;
      if (state) { rose = true; blockedAt = changedAt; } else clearedAt = changedAt;
      Serial.printf("  [IR %d] %s at %lu ms\n", pin, state ? "BLOCKED" : "clear", changedAt);
    }
  }
};
Sensor entryIR{IR_ENTRY, ENTRY_CONFIRM}, exitIR{IR_EXIT, EXIT_CONFIRM};

unsigned long bagStart = 0, clearStart = 0, stuckElapsed = 0;
unsigned long bagsPassed = 0, alarms = 0, totalTransit = 0, lastTransit = 0, bestTransit = 0, worstTransit = 0;
String faultReason = "";

String events[15]; int evCount = 0, evHead = 0;
void logEvent(const String &msg) {
  String line = "[" + String(millis() / 1000.0, 1) + " s] " + msg;
  Serial.println(line);
  events[evHead] = line; evHead = (evHead + 1) % 15; if (evCount < 15) evCount++;
}

// ---- State pattern ----
class Conveyor;
class State {
 public:
  virtual const char *name() = 0;
  virtual void enter(Conveyor &c) {}
  virtual void tick(Conveyor &c, unsigned long now) {}
  virtual void onStart(Conveyor &c) {}
  virtual void onPause(Conveyor &c);
  virtual void onEmergency(Conveyor &c);
  virtual void onReset(Conveyor &c) {}
  virtual ~State() {}
};

class Conveyor {
 public:
  State *current = nullptr;
  void change(State *next) {
    if (current) logEvent(String(current->name()) + " -> " + next->name());
    current = next; current->enter(*this);
  }
};

class IdleState : public State {
 public:
  const char *name() { return "IDLE"; }
  void enter(Conveyor &c) { motor(false); }
  void tick(Conveyor &c, unsigned long now) { bool a = (now / 600) % 2; leds(a, !a); }  // green/red alternate = system off
  void onStart(Conveyor &c);
  void onPause(Conveyor &c) {}
};

class ReadyState : public State {
 public:
  const char *name() { return "READY"; }
  void enter(Conveyor &c) { motor(false); }
  void tick(Conveyor &c, unsigned long now);   // slow green pulse, waits for entry IR
};

class ConveyingState : public State {
 public:
  const char *name() { return "CONVEYING"; }
  void enter(Conveyor &c) { motor(true); bagStart = millis(); logEvent("Baggage detected at ENTRY - motor ON, 5 s timer started"); }
  void tick(Conveyor &c, unsigned long now);
};

class ClearingState : public State {
 public:
  const char *name() { return "CLEARING"; }
  void enter(Conveyor &c) { clearStart = millis(); }
  void tick(Conveyor &c, unsigned long now);
};

class StuckState : public State {
 public:
  const char *name() { return "BAGGAGE_STUCK"; }
  void enter(Conveyor &c) { motor(false); alarms++; logEvent("ALARM: " + faultReason + " - motor stopped"); }
  void tick(Conveyor &c, unsigned long now) { leds(false, (now / 150) % 2); }  // fast red blink
  void onEmergency(Conveyor &c) {}
  void onReset(Conveyor &c);
};

IdleState idleS; ReadyState readyS; ConveyingState conveyingS; ClearingState clearingS; StuckState stuckS;
Conveyor conveyor;

void State::onPause(Conveyor &c) { logEvent("System stopped by operator"); c.change(&idleS); }
void State::onEmergency(Conveyor &c) { faultReason = "emergency stop pressed by operator"; stuckElapsed = 0; c.change(&stuckS); }
void IdleState::onStart(Conveyor &c) { faultReason = ""; logEvent("System started - place baggage at entry"); c.change(&readyS); }
void StuckState::onReset(Conveyor &c) { faultReason = ""; logEvent("Alarm acknowledged, belt cleared"); c.change(&readyS); }

void ReadyState::tick(Conveyor &c, unsigned long now) {
  leds((now % 1500) < 200, false);   // short green flash every 1.5 s = armed
  if (entryIR.rose) c.change(&conveyingS);
}

void ConveyingState::tick(Conveyor &c, unsigned long now) {
  leds(true, false);
  // exit counts while it is blocked (not just at the edge), so an early ignored trigger can't hide the real arrival
  bool glitch = exitIR.state && !entryIR.state && exitIR.blockedAt < entryIR.clearedAt + GLITCH_WINDOW && exitIR.blockedAt + GLITCH_WINDOW > entryIR.clearedAt;
  if (exitIR.rose && glitch) logEvent("Ignored false exit trigger (hand just left entry)");
  if (exitIR.rose && entryIR.state) logEvent("Ignored exit signal while entry still blocked (sensor interference)");
  // real arrival = exit blocked AFTER the bag has left the entry sensor
  bool arrived = exitIR.state && !entryIR.state && exitIR.blockedAt > entryIR.clearedAt && exitIR.blockedAt > bagStart;
  if (arrived && !glitch && now - bagStart >= MIN_TRANSIT) {
    unsigned long t = now - bagStart;
    bagsPassed++; totalTransit += t; lastTransit = t;
    if (!bestTransit || t < bestTransit) bestTransit = t;
    if (t > worstTransit) worstTransit = t;
    logEvent("Baggage reached EXIT in " + String(t / 1000.0, 2) + " s - OK (total " + String(bagsPassed) + ")");
    c.change(&clearingS); return;
  }
  if (now - bagStart > TRANSIT_LIMIT) {
    stuckElapsed = now - bagStart;
    faultReason = "baggage did not reach exit within 5 s";
    c.change(&stuckS);
  }
}

void ClearingState::tick(Conveyor &c, unsigned long now) {
  leds(true, false);
  if (now - clearStart > CLEAR_TIME) { motor(false); c.change(&readyS); }
}

void relayTest() {
  if (conveyor.current != &idleS && conveyor.current != &readyS) { logEvent("Relay test only in IDLE/READY"); return; }
  logEvent("Relay test: 3 clicks");
  for (int i = 0; i < 3; i++) { motor(true); delay(400); motor(false); delay(400); }
}

void command(char ch) {
  ch = tolower(ch);
  if (ch == 's') conveyor.current->onStart(conveyor);
  else if (ch == 'p') conveyor.current->onPause(conveyor);
  else if (ch == 'x') conveyor.current->onEmergency(conveyor);
  else if (ch == 'r') conveyor.current->onReset(conveyor);
  else if (ch == 't') relayTest();
}

void printStatus() {
  Serial.println("---- AEROSAFE status ----");
  Serial.print("State: "); Serial.println(conveyor.current->name());
  Serial.print("Motor: "); Serial.println(motorOn ? "ON" : "OFF");
  Serial.print("Bags passed: "); Serial.println(bagsPassed);
  Serial.print("Alarms: "); Serial.println(alarms);
  Serial.print("Entry IR: "); Serial.print(entryIR.state ? "BLOCKED" : "clear");
  Serial.print(" | Exit IR: "); Serial.println(exitIR.state ? "BLOCKED" : "clear");
}

// ---- web dashboard ----
const char PAGE[] PROGMEM = R"html(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AEROSAFE | Conveyor Control</title><style>
:root{--bg:#070b14;--panel:#0e1524;--panel2:#121b2e;--line:#1f2a40;--txt:#e6ebf5;--mut:#8a97b0;--acc:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--bad:#ef4444}
*{box-sizing:border-box}html,body{margin:0}body{font-family:"Segoe UI",Inter,Roboto,Arial,sans-serif;background:radial-gradient(1200px 600px at 10% -10%,#0f2342 0,transparent 60%),radial-gradient(900px 500px at 110% 10%,#1a1238 0,transparent 55%),var(--bg);color:var(--txt);min-height:100vh}
.top{display:flex;align-items:center;justify-content:space-between;padding:16px 28px;border-bottom:1px solid var(--line);background:rgba(7,11,20,.7);position:sticky;top:0;z-index:5;backdrop-filter:blur(6px)}
.logo{display:flex;align-items:center;gap:12px}.logo svg{width:38px;height:38px}.logo b{font-size:20px;letter-spacing:2px}.logo b span{color:var(--acc)}.logo small{display:block;color:var(--mut);font-size:12px;letter-spacing:.5px;margin-top:2px}
.tr{display:flex;align-items:center;gap:14px;color:var(--mut);font-size:13px}.live{display:flex;align-items:center;gap:8px;padding:6px 12px;border-radius:999px;background:var(--panel);border:1px solid var(--line);font-weight:600;color:var(--txt)}
.live i{width:9px;height:9px;border-radius:50%;background:var(--ok);box-shadow:0 0 0 0 rgba(34,197,94,.6);animation:pulse 1.6s infinite}.live.off i{background:var(--bad);animation:none}
@keyframes pulse{70%{box-shadow:0 0 0 8px rgba(34,197,94,0)}100%{box-shadow:0 0 0 0 rgba(34,197,94,0)}}
main{max-width:1240px;margin:0 auto;padding:22px 28px 40px;display:grid;gap:18px}
.card{background:linear-gradient(180deg,var(--panel2),var(--panel));border:1px solid var(--line);border-radius:18px;padding:20px}
.ttl{font-size:12px;color:var(--mut);letter-spacing:1.4px;text-transform:uppercase;font-weight:600;margin:0 0 14px;display:flex;justify-content:space-between;align-items:center}
.hero{display:grid;grid-template-columns:1fr 300px;gap:18px}@media(max-width:860px){.hero{grid-template-columns:1fr}}
.status{display:flex;align-items:center;gap:20px;padding:24px;border-radius:18px;transition:background .4s,border-color .4s;border:1px solid var(--line)}
.sicon{width:70px;height:70px;border-radius:18px;display:grid;place-items:center;background:rgba(255,255,255,.08);flex:none}.sicon svg{width:38px;height:38px}
.status h1{margin:0;font-size:30px;letter-spacing:1px}.status p{margin:6px 0 0;opacity:.85;font-size:15px}
.chips{display:flex;gap:8px;margin-top:12px;flex-wrap:wrap}.chip{font-size:12px;font-weight:700;padding:5px 11px;border-radius:999px;background:rgba(0,0,0,.25);letter-spacing:.5px}
.alarm{animation:alarm .7s infinite}@keyframes alarm{50%{filter:brightness(.65)}}
.ringc{display:flex;align-items:center;justify-content:center;gap:18px}.ring{position:relative;width:132px;height:132px}.ring svg{transform:rotate(-90deg)}
.ring .num{position:absolute;inset:0;display:grid;place-items:center;text-align:center}.ring .num b{font-size:32px;display:block;line-height:1}.ring .num small{color:var(--mut);font-size:11px;letter-spacing:1px}
.rl{font-size:13px;color:var(--mut);line-height:1.7}.rl b{color:var(--txt)}
.scene svg{width:100%;height:auto;display:block}
.spin{transform-box:fill-box;transform-origin:center}.run .spin{animation:rot .9s linear infinite}.run .spinfast{animation:rot .45s linear infinite}
@keyframes rot{to{transform:rotate(360deg)}}
.belt-top{stroke-dasharray:14 12}.run .belt-top{animation:belt .6s linear infinite}@keyframes belt{to{stroke-dashoffset:-26}}
.beam{transition:stroke .2s,opacity .2s}.beam.hit{animation:beam .4s infinite}@keyframes beam{50%{opacity:.35}}
#bag{transition:transform .3s linear,opacity .4s}#bag.shake>g{animation:shake .25s infinite}@keyframes shake{25%{transform:translateX(-3px)}75%{transform:translateX(3px)}}
.legend{display:flex;gap:18px;flex-wrap:wrap;margin-top:10px;font-size:12px;color:var(--mut)}.legend span{display:flex;align-items:center;gap:6px}.legend i{width:10px;height:10px;border-radius:3px;display:inline-block}
.grid2{display:grid;grid-template-columns:340px 1fr;gap:18px}@media(max-width:960px){.grid2{grid-template-columns:1fr}}
.btn{display:flex;align-items:center;justify-content:center;gap:10px;width:100%;border:0;border-radius:14px;padding:16px;font-size:16px;font-weight:700;color:#fff;cursor:pointer;transition:transform .08s,filter .2s;letter-spacing:.3px}
.btn svg{width:20px;height:20px}.btn:hover{filter:brightness(1.12)}.btn:active{transform:scale(.97)}
.bstart{background:linear-gradient(135deg,#16a34a,#15803d)}.bstop{background:#334155}.bem{background:linear-gradient(135deg,#ef4444,#b91c1c);padding:22px;font-size:19px;box-shadow:0 8px 24px rgba(239,68,68,.25)}.breset{background:linear-gradient(135deg,#3b82f6,#1d4ed8)}
.bgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px}.bgrid .full{grid-column:span 2}.btest{background:transparent;border:1px solid var(--line);color:var(--mut);font-size:13px;padding:10px}
.keys{margin-top:12px;font-size:12px;color:var(--mut);text-align:center}.keys kbd{background:var(--panel);border:1px solid var(--line);border-radius:5px;padding:1px 6px;font-family:inherit;color:var(--txt)}
.kpis{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}@media(max-width:700px){.kpis{grid-template-columns:repeat(2,1fr)}}
.kpi{background:var(--bg);border:1px solid var(--line);border-radius:14px;padding:16px;display:flex;gap:12px;align-items:center}
.kpi .ic{width:42px;height:42px;border-radius:12px;display:grid;place-items:center;flex:none}.kpi .ic svg{width:22px;height:22px}
.kpi .l{font-size:12px;color:var(--mut)}.kpi .v{font-size:24px;font-weight:700;margin-top:2px}
.log{max-height:240px;overflow:auto;display:flex;flex-direction:column;gap:6px}
.ev{display:flex;gap:10px;align-items:flex-start;font-size:13px;padding:8px 10px;border-radius:10px;background:var(--bg);border:1px solid var(--line)}
.ev .t{color:var(--mut);font-family:Consolas,monospace;font-size:12px;min-width:62px;padding-top:1px}.tag{font-size:10px;font-weight:800;padding:3px 7px;border-radius:6px;letter-spacing:.6px;flex:none}
.tok{background:rgba(34,197,94,.15);color:#4ade80}.tbad{background:rgba(239,68,68,.15);color:#f87171}.twarn{background:rgba(245,158,11,.15);color:#fbbf24}.tinfo{background:rgba(56,189,248,.12);color:#7dd3fc}
.toast{position:fixed;bottom:22px;left:50%;transform:translateX(-50%) translateY(80px);background:var(--panel2);border:1px solid var(--line);padding:10px 18px;border-radius:12px;font-size:14px;transition:transform .3s,opacity .3s;opacity:0;z-index:9}.toast.show{transform:translateX(-50%) translateY(0);opacity:1}
</style></head><body>
<div class="top">
 <div class="logo"><svg viewBox="0 0 40 40"><rect width="40" height="40" rx="11" fill="#0e2236"/><rect x="11" y="14" width="18" height="15" rx="3" fill="none" stroke="#38bdf8" stroke-width="2.4"/><path d="M16 14v-3h8v3" fill="none" stroke="#38bdf8" stroke-width="2.4"/><path d="M8 33h24" stroke="#f59e0b" stroke-width="2.4" stroke-linecap="round"/></svg>
  <div><b>AERO<span>SAFE</span></b><small>Airport baggage conveyor &middot; monitoring &amp; fault detection</small></div></div>
 <div class="tr"><span>CSA1108 &middot; OOAD</span><div class="live" id="live"><i></i><span id="livet">Live</span></div><span id="clock"></span></div>
</div>
<main>
 <section class="hero">
  <div class="status" id="status"><div class="sicon" id="sicon"></div><div><h1 id="st">Connecting…</h1><p id="msg">Waiting for ESP32</p>
   <div class="chips"><span class="chip" id="cmot">MOTOR —</span><span class="chip" id="cstate">STATE PATTERN</span></div></div></div>
  <div class="card ringc"><div class="ring"><svg width="132" height="132"><circle cx="66" cy="66" r="54" fill="none" stroke="#1f2a40" stroke-width="11"/><circle id="arc" cx="66" cy="66" r="54" fill="none" stroke="#22c55e" stroke-width="11" stroke-linecap="round" stroke-dasharray="339.3" stroke-dashoffset="339.3" style="transition:stroke-dashoffset .25s linear,stroke .3s"/></svg>
   <div class="num"><div><b id="secs">5.0</b><small>SEC LEFT</small></div></div></div>
   <div class="rl">Transit limit<br><b>5.0 s</b><br>Entry → Exit<br><span id="rtxt">Timer idle</span></div></div>
 </section>

 <section class="card scene" id="scene">
  <div class="ttl">Live conveyor <span id="beltspd">Belt stopped</span></div>
  <svg viewBox="0 0 1000 300" id="conv">
   <defs><linearGradient id="gBelt" x1="0" x2="0" y1="0" y2="1"><stop offset="0" stop-color="#2a3550"/><stop offset="1" stop-color="#151d30"/></linearGradient>
    <linearGradient id="gMotor" x1="0" x2="0" y1="0" y2="1"><stop offset="0" stop-color="#f2c230"/><stop offset="1" stop-color="#b8860b"/></linearGradient></defs>
   <rect x="0" y="262" width="1000" height="38" fill="#0b1120"/><line x1="0" y1="262" x2="1000" y2="262" stroke="#1f2a40"/>
   <g fill="#1a2438"><rect x="215" y="200" width="14" height="62"/><rect x="480" y="200" width="14" height="62"/><rect x="760" y="200" width="14" height="62"/></g>
   <rect x="170" y="168" width="680" height="34" rx="17" fill="url(#gBelt)" stroke="#2c3a58"/>
   <line class="belt-top" x1="186" y1="170" x2="834" y2="170" stroke="#4b5b80" stroke-width="3"/>
   <line class="belt-top" x1="186" y1="200" x2="834" y2="200" stroke="#33415e" stroke-width="3" style="animation-direction:reverse"/>
   <g><circle cx="187" cy="185" r="22" fill="#26324c" stroke="#3b4a6b" stroke-width="2"/><g class="spin"><circle cx="187" cy="185" r="15" fill="none" stroke="#5b6b90" stroke-width="2"/><path d="M187 170v30M172 185h30M176 174l22 22M198 174l-22 22" stroke="#8a97b0" stroke-width="2.4"/></g><circle cx="187" cy="185" r="4" fill="#cbd5e1"/></g>
   <g><circle cx="833" cy="185" r="22" fill="#26324c" stroke="#3b4a6b" stroke-width="2"/><g class="spin"><circle cx="833" cy="185" r="15" fill="none" stroke="#5b6b90" stroke-width="2"/><path d="M833 170v30M818 185h30M822 174l22 22M844 174l-22 22" stroke="#8a97b0" stroke-width="2.4"/></g><circle cx="833" cy="185" r="4" fill="#cbd5e1"/></g>
   <g id="motor"><rect x="40" y="150" width="96" height="70" rx="10" fill="url(#gMotor)" stroke="#8a6a08" stroke-width="2"/>
    <rect x="48" y="158" width="44" height="54" rx="6" fill="#d9a91a" opacity=".55"/>
    <g class="spin spinfast"><circle cx="70" cy="185" r="17" fill="#3d2f05"/><path d="M70 170 L74 185 L70 200 L66 185Z" fill="#f2c230"/><path d="M55 185 L70 181 L85 185 L70 189Z" fill="#f2c230"/></g><circle cx="70" cy="185" r="4" fill="#fff6d0"/>
    <rect x="136" y="180" width="30" height="10" rx="3" fill="#94a3b8"/>
    <text x="88" y="240" fill="#8a97b0" font-size="13" text-anchor="middle" font-weight="600">BO MOTOR</text>
    <circle id="mled" cx="124" cy="160" r="5" fill="#334155"/></g>
   <g id="sens1"><rect x="296" y="40" width="10" height="70" fill="#25314a"/><rect x="278" y="20" width="46" height="26" rx="6" fill="#1f5fa8" stroke="#2f7ad1"/><circle cx="292" cy="33" r="5" fill="#e5e7eb"/><circle cx="310" cy="33" r="5" fill="#111827"/>
    <line id="beam1" class="beam" x1="301" y1="110" x2="301" y2="166" stroke="#22c55e" stroke-width="4" stroke-dasharray="6 5"/><text x="301" y="290" fill="#8a97b0" font-size="13" text-anchor="middle" font-weight="600">ENTRY IR</text></g>
   <g id="sens2"><rect x="694" y="40" width="10" height="70" fill="#25314a"/><rect x="676" y="20" width="46" height="26" rx="6" fill="#1f5fa8" stroke="#2f7ad1"/><circle cx="690" cy="33" r="5" fill="#e5e7eb"/><circle cx="708" cy="33" r="5" fill="#111827"/>
    <line id="beam2" class="beam" x1="699" y1="110" x2="699" y2="166" stroke="#22c55e" stroke-width="4" stroke-dasharray="6 5"/><text x="699" y="290" fill="#8a97b0" font-size="13" text-anchor="middle" font-weight="600">EXIT IR</text></g>
   <g id="bag" opacity="0"><g><rect x="-34" y="112" width="68" height="54" rx="9" fill="#f59e0b" id="bagbody"/><rect x="-34" y="112" width="68" height="54" rx="9" fill="none" stroke="#b45309" stroke-width="2"/>
    <path d="M-12 112v-12h24v12" fill="none" stroke="#b45309" stroke-width="4" stroke-linejoin="round"/><line x1="-34" y1="130" x2="34" y2="130" stroke="#b45309" stroke-width="2" opacity=".6"/>
    <rect x="-8" y="138" width="16" height="10" rx="2" fill="#fde68a"/></g></g>
   <g id="stuckmark" opacity="0"><circle cx="0" cy="78" r="16" fill="#ef4444"/><text x="0" y="84" fill="#fff" font-size="20" font-weight="800" text-anchor="middle">!</text></g>
  </svg>
  <div class="legend"><span><i style="background:#22c55e"></i>Beam clear</span><span><i style="background:#f59e0b"></i>Object detected</span><span><i style="background:#ef4444"></i>Fault</span><span><i style="background:#f2c230"></i>Motor driving belt</span></div>
 </section>

 <section class="grid2">
  <div class="card"><div class="ttl">Controls</div><div class="bgrid">
   <button class="btn bstart" onclick="cmd('s')"><svg viewBox="0 0 24 24" fill="currentColor"><path d="M7 4l13 8-13 8z"/></svg>Start</button>
   <button class="btn bstop" onclick="cmd('p')"><svg viewBox="0 0 24 24" fill="currentColor"><rect x="6" y="6" width="12" height="12" rx="2"/></svg>Stop</button>
   <button class="btn bem full" onclick="cmd('x')"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4"><path d="M12 3l10 18H2z"/><path d="M12 10v5M12 18v.5"/></svg>EMERGENCY STOP</button>
   <button class="btn breset full" onclick="cmd('r')"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4"><path d="M4 12a8 8 0 1 0 2.5-5.8"/><path d="M4 4v5h5"/></svg>Acknowledge &amp; Reset</button>
   <button class="btn btest full" onclick="cmd('t')">Relay test</button></div>
   <div class="keys">Shortcuts: <kbd>S</kbd> start &nbsp;<kbd>X</kbd> emergency &nbsp;<kbd>R</kbd> reset</div></div>
  <div class="card"><div class="ttl">Performance</div><div class="kpis">
   <div class="kpi"><div class="ic" style="background:rgba(34,197,94,.14);color:#4ade80"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><rect x="5" y="8" width="14" height="12" rx="2"/><path d="M9 8V5h6v3"/></svg></div><div><div class="l">Bags delivered</div><div class="v" id="passed">0</div></div></div>
   <div class="kpi"><div class="ic" style="background:rgba(239,68,68,.14);color:#f87171"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M12 3l10 18H2z"/><path d="M12 10v5"/></svg></div><div><div class="l">Stuck alarms</div><div class="v" id="alarms">0</div></div></div>
   <div class="kpi"><div class="ic" style="background:rgba(56,189,248,.14);color:#7dd3fc"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><circle cx="12" cy="12" r="8"/><path d="M12 8v4l3 2"/></svg></div><div><div class="l">Last transit</div><div class="v" id="last">—</div></div></div>
   <div class="kpi"><div class="ic" style="background:rgba(168,85,247,.14);color:#c4b5fd"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M4 18l5-6 4 3 7-9"/></svg></div><div><div class="l">Average transit</div><div class="v" id="avg">—</div></div></div>
   <div class="kpi"><div class="ic" style="background:rgba(245,158,11,.14);color:#fbbf24"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M13 3L5 14h6l-1 7 8-11h-6z"/></svg></div><div><div class="l">Fastest / slowest</div><div class="v" id="bw" style="font-size:19px">—</div></div></div>
   <div class="kpi"><div class="ic" style="background:rgba(34,197,94,.14);color:#4ade80"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M5 12l4 4 10-10"/></svg></div><div><div class="l">Success rate</div><div class="v" id="rate">—</div></div></div>
  </div></div>
 </section>

 <section class="card"><div class="ttl">Event log <span id="evc"></span></div><div class="log" id="log"></div></section>
</main>
<div class="toast" id="toast"></div>
<script>
const $=id=>document.getElementById(id);
const IC={idle:'<svg viewBox="0 0 24 24" fill="none" stroke="#cbd5e1" stroke-width="2"><circle cx="12" cy="12" r="9"/><path d="M10 9v6M14 9v6"/></svg>',
 ready:'<svg viewBox="0 0 24 24" fill="none" stroke="#e0f2fe" stroke-width="2"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="3" fill="#e0f2fe"/></svg>',
 run:'<svg viewBox="0 0 24 24" fill="none" stroke="#dcfce7" stroke-width="2"><path d="M3 17h18M6 17l3-8h6l3 8"/><circle cx="8" cy="20" r="1.5"/><circle cx="16" cy="20" r="1.5"/></svg>',
 ok:'<svg viewBox="0 0 24 24" fill="none" stroke="#dcfce7" stroke-width="2.4"><circle cx="12" cy="12" r="9"/><path d="M8 12l3 3 5-6"/></svg>',
 bad:'<svg viewBox="0 0 24 24" fill="none" stroke="#fee2e2" stroke-width="2.4"><path d="M12 3l10 18H2z"/><path d="M12 10v5M12 18v.5"/></svg>'};
const S={IDLE:['SYSTEM IDLE','linear-gradient(135deg,#1e293b,#111827)','Press Start to arm the conveyor',IC.idle],
 READY:['READY','linear-gradient(135deg,#075985,#0c4a6e)','Armed — place baggage at the entry sensor',IC.ready],
 CONVEYING:['CONVEYING','linear-gradient(135deg,#15803d,#14532d)','Baggage moving towards the exit sensor',IC.run],
 CLEARING:['DELIVERED','linear-gradient(135deg,#16a34a,#166534)','Baggage passed the exit sensor',IC.ok],
 BAGGAGE_STUCK:['BAGGAGE STUCK','linear-gradient(135deg,#dc2626,#7f1d1d)','',IC.bad]};
const X1=301,X2=699,XEND=900;let bagX=X1,ac=null,siren=null,prev='',lastLogLen=-1;
function unlock(){if(!ac)ac=new(window.AudioContext||window.webkitAudioContext)();if(ac.state==='suspended')ac.resume();}
function sirenOn(){unlock();if(siren||!ac)return;const o=ac.createOscillator(),g=ac.createGain();o.type='sawtooth';g.gain.value=0.3;o.connect(g);g.connect(ac.destination);o.start();
 let up=true;const t=setInterval(()=>{o.frequency.setTargetAtTime(up?1100:600,ac.currentTime,0.15);up=!up},450);siren={o,t};}
function sirenOff(){if(!siren)return;clearInterval(siren.t);siren.o.stop();siren=null;}
function say(s){try{speechSynthesis.cancel();speechSynthesis.speak(new SpeechSynthesisUtterance(s));}catch(e){}}
function toast(t){const e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(e._t);e._t=setTimeout(()=>e.classList.remove('show'),1400);}
const CN={s:'Start sent',p:'Stop sent',x:'Emergency stop sent',r:'Reset sent',t:'Relay test sent'};
function cmd(c){unlock();toast(CN[c]||'Sent');fetch('/cmd?c='+c).then(refresh).catch(()=>toast('ESP32 not reachable'));}
document.addEventListener('keydown',e=>{const k=e.key.toLowerCase();if('sxr'.includes(k)&&k.length===1)cmd(k);});
function f(ms){return (ms/1000).toFixed(2)+' s'}
function tagFor(m){if(/ALARM|FAULT|EMERGENCY/i.test(m))return['ALARM','tbad'];if(/OK|reached EXIT/i.test(m))return['OK','tok'];if(/Ignored|Warning/i.test(m))return['FILTER','twarn'];if(/motor ON|detected/i.test(m))return['BAG','tinfo'];return['INFO','tinfo'];}
function beam(id,blocked,fault){const b=$(id);b.setAttribute('stroke',fault?'#ef4444':blocked?'#f59e0b':'#22c55e');b.classList.toggle('hit',blocked||fault);}
function refresh(){fetch('/status').then(r=>r.json()).then(d=>{
 $('live').classList.remove('off');$('livet').textContent='Live';
 const s=S[d.state]||[d.state,'#1e293b','',IC.idle],st=$('status'),stuck=d.state==='BAGGAGE_STUCK';
 st.style.background=s[1];st.classList.toggle('alarm',stuck);$('sicon').innerHTML=s[3];$('st').textContent=s[0];
 $('msg').textContent=stuck?('Reason: '+d.fault+' — clear the belt, then Acknowledge & Reset'):s[2];
 $('cmot').textContent='MOTOR '+(d.motor?'ON':'OFF');$('cstate').textContent=d.state.replace('_',' ');
 // countdown ring
 let left=d.limit,frac=0,col='#22c55e',rt='Timer idle';
 if(d.state==='CONVEYING'){left=Math.max(d.limit-d.elapsed,0);frac=d.elapsed/d.limit;col=frac>0.8?'#ef4444':frac>0.55?'#f59e0b':'#22c55e';rt='Running…';}
 else if(d.state==='CLEARING'){left=d.limit-d.last;frac=d.last/d.limit;rt='Reached in '+f(d.last);}
 else if(stuck){left=0;frac=1;col='#ef4444';rt='Limit exceeded';}
 $('arc').style.strokeDashoffset=339.3*(1-Math.min(frac,1));$('arc').setAttribute('stroke',col);$('secs').textContent=(left/1000).toFixed(1);$('rtxt').textContent=rt;
 // scene
 const sc=$('conv');sc.classList.toggle('run',d.motor);$('mled').setAttribute('fill',d.motor?'#22c55e':stuck?'#ef4444':'#334155');
 $('beltspd').textContent=d.motor?'Belt running':'Belt stopped';
 beam('beam1',d.ir1,false);beam('beam2',d.ir2,stuck);
 const bag=$('bag');let show=true;
 if(d.state==='CONVEYING'){bagX=X1+(X2-X1)*Math.min(d.elapsed/d.limit,0.97);}
 else if(d.state==='CLEARING'){bagX=XEND;}
 else if(stuck){}
 else if(d.ir1){bagX=X1;}
 else show=false;
 bag.setAttribute('opacity',show?(d.state==='CLEARING'?0.5:1):0);bag.style.transform='translateX('+bagX+'px)';
 bag.classList.toggle('shake',stuck);$('bagbody').setAttribute('fill',stuck?'#ef4444':'#f59e0b');
 const sm=$('stuckmark');sm.setAttribute('opacity',stuck?1:0);sm.style.transform='translateX('+bagX+'px)';
 // kpis
 $('passed').textContent=d.passed;$('alarms').textContent=d.alarms;$('last').textContent=d.last?f(d.last):'—';
 $('avg').textContent=d.passed?f(d.avg):'—';$('bw').textContent=d.passed?(f(d.best)+' / '+f(d.worst)):'—';
 const tot=d.passed+d.alarms;$('rate').textContent=tot?Math.round(100*d.passed/tot)+'%':'—';
 // log
 const sig=d.log.length+'|'+(d.log[d.log.length-1]||'');
 if(sig!==lastLogLen){lastLogLen=sig;$('evc').textContent=d.log.length+' recent';
  $('log').innerHTML=d.log.slice().reverse().map(l=>{const m=l.match(/^\[(.*?)\]\s*(.*)$/)||[0,'',l];const tg=tagFor(m[2]);
   return '<div class="ev"><span class="t">'+m[1]+'</span><span class="tag '+tg[1]+'">'+tg[0]+'</span><span>'+m[2].replace(/</g,'&lt;')+'</span></div>';}).join('');}
 // alarm sound
 if(stuck){sirenOn();if(prev!=='BAGGAGE_STUCK')say('Warning! Baggage stuck on the conveyor. Motor stopped.');}else sirenOff();
 prev=d.state;
}).catch(()=>{$('live').classList.add('off');$('livet').textContent='Offline';})}
document.addEventListener('click',unlock);
setInterval(()=>{$('clock').textContent=new Date().toLocaleTimeString()},1000);
setInterval(refresh,250);refresh();
</script></body></html>
)html";

String jsonEscape(const String &s) { String o; for (char ch : s) { if (ch == '"' || ch == '\\') o += '\\'; o += ch; } return o; }
String b(bool v) { return v ? "true" : "false"; }

void handleStatus() {
  unsigned long now = millis();
  unsigned long el = (conveyor.current == &conveyingS) ? now - bagStart : 0;
  String j = "{\"state\":\"" + String(conveyor.current->name()) + "\",\"fault\":\"" + jsonEscape(faultReason) + "\"";
  j += ",\"motor\":" + b(motorOn) + ",\"elapsed\":" + String(el) + ",\"limit\":" + String(TRANSIT_LIMIT) + ",\"stuckat\":" + String(stuckElapsed);
  j += ",\"passed\":" + String(bagsPassed) + ",\"alarms\":" + String(alarms);
  j += ",\"avg\":" + String(bagsPassed ? totalTransit / bagsPassed : 0) + ",\"last\":" + String(lastTransit);
  j += ",\"best\":" + String(bestTransit) + ",\"worst\":" + String(worstTransit);
  j += ",\"ir1\":" + b(entryIR.state) + ",\"ir2\":" + b(exitIR.state) + ",\"log\":[";
  for (int i = 0; i < evCount; i++) {
    int idx = (evHead - evCount + i + 15) % 15;
    if (i) j += ",";
    j += "\"" + jsonEscape(events[idx]) + "\"";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleCmd() {
  if (server.hasArg("c") && server.arg("c").length()) command(server.arg("c")[0]);
  server.send(200, "text/plain", "ok");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_GRN, OUTPUT); pinMode(LED_RED, OUTPUT); pinMode(RELAY, OUTPUT_OPEN_DRAIN);  // open-drain: HIGH = released, so the 5V relay turns fully off
  pinMode(IR_ENTRY, INPUT_PULLUP); pinMode(IR_EXIT, INPUT_PULLUP);
  motor(false);
  delay(300);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("\nConnecting to "); Serial.print(WIFI_SSID);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); Serial.print("."); leds(true, true); delay(250); leds(false, false); }
  String url;
  if (WiFi.status() == WL_CONNECTED) {
    url = "http://" + WiFi.localIP().toString();
    if (MDNS.begin("aerosafe")) MDNS.addService("http", "tcp", 80);
    Serial.println(" connected");
  } else {
    Serial.println(" not found, starting own WiFi");
    WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS);
    url = "http://" + WiFi.softAPIP().toString();
  }
  server.on("/", []() { server.send(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/cmd", handleCmd);
  server.begin();
  Serial.println("\nAEROSAFE conveyor ready.");
  Serial.println("Dashboard: " + url + "   (laptop must be on the same WiFi)");
  Serial.println("Serial: s=start p=stop x=emergency r=reset t=relay test i=status");
  conveyor.change(&idleS);
}

void loop() {
  unsigned long now = millis();
  entryIR.update(now); exitIR.update(now);
  server.handleClient();
  if (Serial.available()) {
    char ch = Serial.read();
    if (tolower(ch) == 'i') printStatus(); else command(ch);
  }
  conveyor.current->tick(conveyor, now);
}
