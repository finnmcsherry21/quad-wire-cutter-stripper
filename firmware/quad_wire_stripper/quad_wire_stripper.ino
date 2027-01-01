/*
 * Quad wire cutter + stripper, ESP32 DevKit V1, Arduino-ESP32 core 4.x. No libraries to install.
 * Untested on hardware. Bring up with no blades fitted (see README).
 *
 * Serial, 115200 baud:
 *   awg 22 | strip 10 | length 100 | count 5   job settings
 *   lane 1..4      pick a wire          loaded      wire is pushed flush with the shuttle nose
 *   run            same as START
 *   jaw 0..166     move the blade cam   pinch 0|1   both pinches (1 = closed)
 *   feed 100       feed wheel only, mm   off   release servos and motors   status
 * Serial is not read during a run. Only the STOP button stops one.
 *
 * Mini Factory link (mf_link.h): JSON lines on the same USB serial port, e.g.
 *   {"cmd":"arm","awg":22,"strip_mm":10,"length_mm":100,"count":5,"lane":1}  -> token
 *   {"cmd":"cut","token":"...","slide_confirmed":true}                      -> starts
 *   {"cmd":"status"}   {"cmd":"abort"}   {"cmd":"loaded","lane":1}
 * The same JSON works over Wi-Fi HTTP (/api/status, /api/arm, /api/cut, /api/abort) and MQTT when
 * link_config.h has a Wi-Fi name. USB serial and Wi-Fi are both polled during a run, so abort works.
 */
#include <Arduino.h>
#include "cycle.h"

// ---- pins (README) ----
constexpr int UP_STEP = 25, UP_DIR = 26, DN_STEP = 27, DN_DIR = 23, EN = 13;
constexpr int SV_JAW = 18, SV_SEL = 19, SV_UP = 21, SV_DN = 22;
constexpr int BTN_START = 32, BTN_LANE = 33, BTN_STOP = 4;
// Better: wire STOP to the NC contact of a limit switch and set this true. A broken wire then stops the machine.
// V4: default true for series NC E-stop + V-153-1C25 blade-guard safety interlock on GPIO 4
constexpr bool STOP_NORMALLY_CLOSED = true;

// ---- set these on the bench ----
constexpr bool UP_REVERSE = false, DN_REVERSE = false;    // flip if positive feed runs the wrong way
constexpr float JAW_US0 = 600, JAW_US_PER_DEG = 10.0f;    // MG996R: pulse at cam 0 (open), slope
constexpr float SEL_US0 = 1500, SEL_US_PER_DEG = 10.3f;   // MS18: pulse with the carriage centred
constexpr float PINCH_CLOSED_US = 700, PINCH_OPEN_US = 2245;  // 150 deg of lift cam
constexpr float FEED_TRIM = 1.000f;                       // measured length / commanded length, inverted

// ---- limits from docs/ENGINEERING_ANALYSIS.md ----
constexpr float STEPS_PER_MM = 200 * 16 / (2 * PI * 5.0f);  // 101.9
constexpr float FEED_SPEED = 40, STRIP_SPEED = 8;           // mm/s
constexpr float ACCEL = 300;                                // mm/s2
constexpr float JAW_DEG_S = 180, CUT_DEG_S = 90;            // slow cut keeps servo current down
constexpr float CAM_CUT = 174;

void pollLinks();   // mf_link.h: USB serial JSON + Wi-Fi, safe to call inside motion waits
void mfPieceStart(); void mfPieceDone(float secs); void mfJobStart(); void mfJobEnd(bool ok); void mfRunPending(); void mfSetup();

Job job = {22, 10, 100};
int batch = 1, lane = 0;
float supplyX[4] = {X_LOAD, X_LOAD, X_LOAD, X_LOAD};
bool stopped = false, homed = false;
float jawDeg = 0;

bool stopPressed() {
  static uint32_t t0 = 0;
  bool raw = digitalRead(BTN_STOP) == (STOP_NORMALLY_CLOSED ? HIGH : LOW);
  if (!raw) { t0 = 0; return stopped; }
  if (!t0) t0 = micros() | 1;
  if (micros() - t0 > 3000) stopped = true;      // 3 ms filter against motor noise
  return stopped;
}
bool waitMs(uint32_t ms) { for (uint32_t t = millis(); millis() - t < ms;) { pollLinks(); if (stopPressed()) return false; delay(1); } return true; }

// ---- servos: 50 Hz, 14 bit ----
void servoUs(int pin, float us) { ledcWrite(pin, (uint32_t)lroundf(us * 16384 / 20000)); }
void servoOff(int pin) { ledcWrite(pin, 0); }
bool moveJaw(float deg, float speed) {
  deg = constrain(deg, 0.0f, CAM_CUT);
  while (fabsf(deg - jawDeg) > 0.01f) {
    jawDeg += constrain(deg - jawDeg, -speed * 0.02f, speed * 0.02f);
    servoUs(SV_JAW, JAW_US0 + JAW_US_PER_DEG * jawDeg);
    if (!waitMs(20)) return false;
  }
  return waitMs(120);
}

// ---- steppers ----
uint32_t motorOnStartMs = 0, motorAccumMs = 0;
void motors(bool on) {
  static bool wasOn = false;
  uint32_t now = millis();
  if (on && !wasOn) motorOnStartMs = now;
  if (!on && wasOn) motorAccumMs += (now - motorOnStartMs);
  wasOn = on;
  digitalWrite(EN, on ? LOW : HIGH);
}
bool thermalCooldownIfNeeded() {
  if (motorAccumMs >= 45000UL) {
    motors(false);
    Serial.println("INFO thermal cooldown (10 s) to keep PLA motor plates < 50 C");
    motorAccumMs = 0;
    return waitMs(10000);
  }
  return true;
}
struct Machine {
  bool jawOpen() { return moveJaw(0, JAW_DEG_S); }
  bool jawStrip(float deg) { return moveJaw(deg, JAW_DEG_S); }
  bool jawCut() { return moveJaw(CAM_CUT, CUT_DEG_S) && waitMs(150); }
  // One pinch servo at a time, so their start-up currents do not add up.
  bool pinch(bool up, bool dn) {
    servoUs(SV_UP, up ? PINCH_CLOSED_US : PINCH_OPEN_US); if (!waitMs(400)) return false;
    servoUs(SV_DN, dn ? PINCH_CLOSED_US : PINCH_OPEN_US); return waitMs(400);
  }
  bool feed(float up, float dn, float speed) {
    long nu = lroundf(fabsf(up) * STEPS_PER_MM * FEED_TRIM), nd = lroundf(fabsf(dn) * STEPS_PER_MM * FEED_TRIM);
    long n = max(nu, nd);
    if (!n) return !stopPressed();
    motors(true); 
    digitalWrite(UP_DIR, (up > 0) != UP_REVERSE); digitalWrite(DN_DIR, (dn > 0) != DN_REVERSE);
    if (!waitMs(5)) return false;
    const float vmax = speed * STEPS_PER_MM, a = ACCEL * STEPS_PER_MM, v0 = 150;
    uint32_t next = micros(), tStartMs = millis();
    for (long i = 0; i < n; i++) {
      if ((i & 63) == 0) pollLinks();
      if (stopPressed()) return false;
      float v = min(vmax, sqrtf(v0 * v0 + 2 * a * min(i, n - 1 - i)));
      if (i < nu) digitalWrite(UP_STEP, HIGH);
      if (i < nd) digitalWrite(DN_STEP, HIGH);
      delayMicroseconds(3);
      digitalWrite(UP_STEP, LOW); digitalWrite(DN_STEP, LOW);
      next += (uint32_t)(1e6f / v);
      while ((int32_t)(micros() - next) < 0) {}
    }
    return true;
  }
} machine;

// Safe state: motors off, blades open. Pinches stay as they are so the wire is not dropped.
void makeSafe(const char *why) {
  motors(false);
  servoUs(SV_JAW, JAW_US0); jawDeg = 0;
  Serial.printf("STOPPED: %s\n", why);
}
bool selectLane(int l) {
  lane = l;
  servoUs(SV_UP, PINCH_OPEN_US); if (!waitMs(400)) return false;
  servoUs(SV_DN, PINCH_OPEN_US); if (!waitMs(400)) return false;
  float dy = -(l - 1.5f) * 4.6f;                                  // carriage travel, 8 mm crank
  servoUs(SV_SEL, SEL_US0 - SEL_US_PER_DEG * degrees(asinf(dy / 8.0f)));
  if (!waitMs(500)) return false;
  servoUs(SV_UP, PINCH_CLOSED_US);
  Serial.printf("Wire %d\n", l + 1);
  return waitMs(400);
}
void runBatch() {
  if (!validJob(job)) { Serial.printf("ERR job. awg 26-16 even, strip 10-20, length at least %.0f\n", minLength(job.strip)); return; }
  stopped = false;
  if (!homed) { if (!selectLane(lane)) { makeSafe("STOP"); mfJobEnd(false); return; } homed = true; }
  mfJobStart();
  for (int i = 0; i < batch; i++) {
    uint32_t t = millis();
    mfPieceStart();
    if (!runCycle(machine, job, supplyX[lane], STRIP_SPEED, FEED_SPEED)) {
      makeSafe("clear the wire, push it flush with the shuttle nose, then send 'loaded'");
      homed = false; supplyX[lane] = NAN; mfJobEnd(false); return;
    }
    mfPieceDone((millis() - t) / 1000.0f);
    Serial.printf("DONE %d/%d %.1f s\n", i + 1, batch, (millis() - t) / 1000.0f);
  }
  motors(false);
  mfJobEnd(true);
}
bool ready() { if (!isnan(supplyX[lane])) return true; Serial.println("ERR wire position unknown. Reload it and send 'loaded'"); return false; }

void command(String s) {
  s.trim(); s.toLowerCase();
  int sp = s.indexOf(' '); String c = sp < 0 ? s : s.substring(0, sp); float v = sp < 0 ? 0 : s.substring(sp + 1).toFloat();
  if (c == "awg") job.awg = (int)v;
  else if (c == "strip") job.strip = v;
  else if (c == "length") job.length = v;
  else if (c == "count") batch = constrain((int)v, 1, 500);
  else if (c == "lane" && v >= 1 && v <= 4) { stopped = false; homed = selectLane((int)v - 1); }
  else if (c == "loaded") supplyX[lane] = X_LOAD;
  else if (c == "run") { if (ready()) runBatch(); return; }
  else if (c == "jaw") { stopped = false; moveJaw(v, 60); }
  else if (c == "pinch") { stopped = false; machine.pinch(v > 0, v > 0); }
  else if (c == "feed") { stopped = false; if (machine.feed(constrain(v, -500.0f, 500.0f), 0, 20)) supplyX[lane] += v; motors(false); }
  else if (c == "off") { motors(false); for (int p : {SV_JAW, SV_SEL, SV_UP, SV_DN}) servoOff(p); homed = false; }
  else if (c != "status") { Serial.println("ERR unknown command"); return; }
  Serial.printf("awg %d strip %.1f length %.1f count %d wire %d %s\n", job.awg, job.strip, job.length, batch, lane + 1,
                validJob(job) ? "ok" : "INVALID");
}
bool pressed(int pin, bool &was) {
  bool now = digitalRead(pin) == LOW;
  if (now && !was) { delay(20); now = digitalRead(pin) == LOW; }
  bool edge = now && !was; was = now; return edge;
}

void setup() {
  digitalWrite(EN, HIGH); pinMode(EN, OUTPUT); digitalWrite(EN, HIGH);    // motors off first
  for (int p : {UP_STEP, UP_DIR, DN_STEP, DN_DIR}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : {BTN_START, BTN_LANE, BTN_STOP}) pinMode(p, INPUT_PULLUP);
  Serial.begin(115200);
  for (int p : {SV_JAW, SV_SEL, SV_UP, SV_DN}) ledcAttach(p, 50, 14);
  servoUs(SV_JAW, JAW_US0);                                               // blades open, nothing else moves
  Serial.println("Quad wire stripper ready. Blades are exposed: unplug the battery before reaching in.");
  mfSetup();
}
void loop() {
  static bool a = true, b = true; static String line;                      // true: a button held at boot is ignored
  if (pressed(BTN_START, a) && ready()) runBatch();
  if (pressed(BTN_LANE, b)) { stopped = false; homed = selectLane((lane + 1) % 4); }
  pollLinks();          // USB serial (text commands and Mini Factory JSON) + Wi-Fi HTTP/MQTT
  mfRunPending();       // a slide-confirmed Mini Factory job starts here
  delay(2);
}

#include "mf_link.h"
