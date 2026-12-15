/*
  Cat feeder v3 - tilting shelf dispenser + LOAD CELL scale (ESP32-C3 SuperMini + SG90 + HX711)
  -----------------------------------------------------------------------------------------------
  At rest the shelf is level: kibble forms a small heap under the lip and stops by itself.
  A spring holds the shelf level whenever the servo is off (fail-safe).

  AUTOMATIC: the bowl stands on a bar load cell read by an HX711. The sketch knows the weight of the
  kibble in the bowl (in grams, after the one-time calibration below).
    kibble below MIN_GRAMS for BOWL_EMPTY_MS -> a meal starts: one burst, wait REFILL_WAIT_MS, weigh,
                                                 again until TARGET_GRAMS is reached (max MAX_BURSTS_PER_MEAL).
    Nothing is dispensed when: the bowl is missing (weight well below zero), something heavy is on the
    plate (the cat), the scale is not calibrated, or the HX711 does not answer.
    Safety cap: at most MAX_BURSTS_PER_HOUR automatic bursts in any 60 min.
  SIDE BUTTON (or BOOT):
    short press                 -> fill the bowl up to TARGET_GRAMS now, even if it is not below MIN_GRAMS
                                   (nothing if it already holds TARGET_GRAMS or more; ignores the hourly cap).
                                   Scale not calibrated / HX711 silent -> one plain burst instead.
    long press (LONG_PRESS_MS)  -> TARE: sets zero with the EMPTY bowl on the plate.
                                   The blue LED blinks 3 times when the zero is saved.

  ONE-TIME CALIBRATION (Serial Monitor, 115200 baud, line ending = Newline). Saved in flash.
    1. empty bowl on the plate           -> send  z        (zero)
    2. put a known weight in the bowl    -> send  k 200    (here 200 g: a full glass, a phone... weigh it first)
    3. send  w  to read the weight. Redo  z  any time the bowl is empty and it no longer reads about 0.

  Wiring
    servo brown -> GND, red -> 5V, orange -> GPIO 4; 470-1000 uF capacitor across 5V and GND near the servo
    Side push button: GPIO 3 and GND
    HX711: VCC -> 3V3, GND -> GND, DT -> GPIO 5, SCK -> GPIO 7   (pads 3V3, GND, DT, SCK)
    These pins match the DIY feeder PCB (feeder_pcb_padmap.png).
    Load cell -> HX711: red -> E+, black -> E-, white -> A-, green -> A+
      (if the weight goes DOWN when you add kibble, swap white and green)

  Serial commands
    angle 0..180 -> go there and hold      r / t / c -> rest / tilted / one burst
    a -> automatic mode on/off              w -> weight      z -> zero      k <grams> -> calibrate
*/
#include <Preferences.h>


// ---------------- settings ----------------
const int SERVO_PIN  = 4;     // servo signal
const int SIDE_BUTTON_PIN = 3; // 22 mm side button, wired between GPIO 3 and GND (LOW when pressed)
const int BOOT_BUTTON_PIN = 9; // BOOT button on the SuperMini, kept as a second trigger
const int LED_PIN    = 8;     // on-board blue LED (LOW = on)

int REST_ANGLE = 96;          // shelf level, lever resting on its stop (mount the horn at 90 deg)
int TILT_DIR   = -1;          // +1 or -1: which way tips the shelf FORWARD (front edge down)
int TILT_DEG   = 20;          // how far to tip for dispensing
int SHAKE_DEG  = 20;           // extra forward tip at the peak of each shake: peak = TILT_DEG + SHAKE_DEG
const int MAX_TILT = 40;      // never tip further than this

const int SERVO_MIN_US = 400;   // pulse for 0 deg
const int SERVO_MAX_US = 2400;  // pulse for 180 deg

const int STEP_DEG     = 1;     // small steps
const int STEP_MS      = 12;    // ms per step when tilting / returning
const int SHAKE_STEP_MS = 6;    // faster steps while shaking
const int SHAKES       = 8;     // shakes per burst (more shakes = bigger portion)
const int HOLD_MS      = 300;   // pause tilted before shaking
const int SETTLE_MS    = 400;   // pause after returning level
const int PORTIONS     = 1;     // bursts per automatic trigger
const int MIN_SHAKES   = 2;     // a quick press on the button still gives this many shakes
const unsigned long MAX_HOLD_MS = 30000;  // (not used by the button any more)
const unsigned long LONG_PRESS_MS = 2000; // hold the button this long to tare instead of dispensing

const int HX_DT_PIN    = 5;     // HX711 DT  (data)
const int HX_SCK_PIN   = 7;     // HX711 SCK (clock)
const float MIN_GRAMS    = 40;    // start a meal when less kibble than this is left in the bowl
const float TARGET_GRAMS = 70;    // dispense until the bowl holds this much
const float BOWL_GONE_GRAMS = -40.0;   // reading below this = the bowl is not on the plate: never dispense
const float TOO_HEAVY_GRAMS = 600.0;   // reading above this = the cat (or a hand) is on the plate: wait
const unsigned long BOWL_EMPTY_MS  = 8000;    // the bowl must stay "empty" this long before a meal starts
const unsigned long REFILL_WAIT_MS = 5000;    // after a burst: let kibble land, then weigh again
const int MAX_BURSTS_PER_MEAL = 8;            // give up after this many bursts without reaching the target (hopper empty?)
const int MAX_BURSTS_PER_HOUR = 16;           // safety cap for automatic bursts
bool autoMode = true;
// ------------------------------------------

const int PWM_FREQ = 50;        // 50 Hz = 20 ms period
const int PWM_BITS = 14;        // 0..16383
const int PWM_CH   = 0;         // only used with core 2.x

int currentAngle = -1;

struct ButtonState {
  int pin;
  const char *name;
  bool stable;
  bool lastRead;
  unsigned long lastChange;
};

ButtonState buttons[] = {
  {SIDE_BUTTON_PIN, "Side", HIGH, HIGH, 0},
  {BOOT_BUTTON_PIN, "BOOT", HIGH, HIGH, 0},
};
const int NUM_BUTTONS = sizeof(buttons) / sizeof(buttons[0]);

// LEDC API changed between ESP32 Arduino core 2.x and 3.x
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH()  ledcAttach(SERVO_PIN, PWM_FREQ, PWM_BITS)
  #define PWM_WRITE(d)  ledcWrite(SERVO_PIN, (d))
#else
  #define PWM_ATTACH()  do { ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS); ledcAttachPin(SERVO_PIN, PWM_CH); } while (0)
  #define PWM_WRITE(d)  ledcWrite(PWM_CH, (d))
#endif

void servoWrite(int angle) {
  angle = constrain(angle, 0, 180);
  int us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = (uint32_t)us * ((1UL << PWM_BITS) - 1) / 20000UL;
  PWM_WRITE(duty);
  currentAngle = angle;
}

void servoOff() {              // no more pulses: servo stops buzzing and draws almost nothing
  PWM_WRITE(0);
}

// ---------------- HX711 load cell (no library needed) ----------------
Preferences prefs;
long  scaleOffset = 0;          // raw reading with the EMPTY bowl on the plate
float scaleFactor = 0;          // raw counts per gram (0 = not calibrated)
const int SC_N = 9;             // median of the last 9 samples (about 1 s at 10 samples/s)
long  scBuf[SC_N];
int   scCount = 0, scPos = 0;
unsigned long scLast = 0;

bool hxReady() {
  return digitalRead(HX_DT_PIN) == LOW;
}

long hxRead() {                 // one 24-bit sample, channel A, gain 128
  long v = 0;
  noInterrupts();
  for (int i = 0; i < 24; i++) {
    digitalWrite(HX_SCK_PIN, HIGH); delayMicroseconds(1);
    v = (v << 1) | digitalRead(HX_DT_PIN);
    digitalWrite(HX_SCK_PIN, LOW);  delayMicroseconds(1);
  }
  digitalWrite(HX_SCK_PIN, HIGH); delayMicroseconds(1);   // 25th pulse: next sample = channel A, gain 128
  digitalWrite(HX_SCK_PIN, LOW);
  interrupts();
  if (v & 0x800000) v |= ~0xFFFFFFL;                      // sign-extend 24 -> 32 bits
  return v;
}

void scaleFlush() {
  scCount = 0;
  scPos = 0;
}

void scalePoll() {
  if (!hxReady()) return;
  scBuf[scPos] = hxRead();
  scPos = (scPos + 1) % SC_N;
  if (scCount < SC_N) scCount++;
  scLast = millis();
}

bool scaleRaw(long &raw) {      // median of the buffer; false until it is full and fresh
  if (scCount < SC_N || millis() - scLast > 1000) return false;
  long t[SC_N];
  for (int i = 0; i < SC_N; i++) t[i] = scBuf[i];
  for (int i = 1; i < SC_N; i++) { long k = t[i]; int j = i - 1; while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; } t[j + 1] = k; }
  raw = t[SC_N / 2];
  return true;
}

bool scaleGrams(float &g) {
  long raw;
  if (scaleFactor == 0 || !scaleRaw(raw)) return false;
  g = (raw - scaleOffset) / scaleFactor;
  return true;
}

bool scaleFreshRaw(long &raw) { // blocking: fill the buffer with new samples (about 1 s)
  scaleFlush();
  unsigned long t0 = millis();
  while (scCount < SC_N && millis() - t0 < 3000) { scalePoll(); delay(2); }
  return scaleRaw(raw);
}

void scaleBegin() {
  pinMode(HX_DT_PIN, INPUT);
  pinMode(HX_SCK_PIN, OUTPUT);
  digitalWrite(HX_SCK_PIN, LOW);
  prefs.begin("feeder", false);
  scaleOffset = prefs.getLong("offset", 0);
  scaleFactor = prefs.getFloat("factor", 0);
}

void scaleReport() {
  long raw;
  if (!scaleFreshRaw(raw)) { Serial.println("HX711 does not answer: check VCC, GND, DT (GPIO 5), SCK (GPIO 7)."); return; }
  if (scaleFactor == 0) Serial.printf("raw %ld (not calibrated: send z with the empty bowl, then k <grams>)\n", raw);
  else Serial.printf("%.1f g   (raw %ld)\n", (raw - scaleOffset) / scaleFactor, raw);
}

void scaleZero() {
  long raw;
  if (!scaleFreshRaw(raw)) { Serial.println("HX711 does not answer."); return; }
  scaleOffset = raw; prefs.putLong("offset", scaleOffset);
  Serial.printf("Zero set with the empty bowl (raw %ld).\n", raw);
}

void scaleCalibrate(float grams) {
  long raw;
  if (grams < 20) { Serial.println("Use a known weight of at least 20 g, e.g.  k 200"); return; }
  if (!scaleFreshRaw(raw)) { Serial.println("HX711 does not answer."); return; }
  float f = (raw - scaleOffset) / grams;
  if (fabs(f) < 1.0) { Serial.println("No change seen: is the weight in the bowl? Did you send z first with the bowl empty?"); return; }
  scaleFactor = f; prefs.putFloat("factor", scaleFactor);
  Serial.printf("Calibrated: %.2f counts per gram%s.\n", scaleFactor, scaleFactor < 0 ? " (negative: fine, or swap the white and green wires)" : "");
}



void moveSmooth(int target) {
  target = constrain(target, 0, 180);
  if (currentAngle < 0) {      // first move after power-up: position unknown, go directly
    servoWrite(target);
    delay(700);
    return;
  }
  int dir = (target > currentAngle) ? 1 : -1;
  while (currentAngle != target) {
    int next = currentAngle + dir * STEP_DEG;
    if ((dir > 0 && next > target) || (dir < 0 && next < target)) next = target;
    servoWrite(next);
    delay(STEP_MS);
  }
}

int tiltAngle()  { return constrain(REST_ANGLE + TILT_DIR * min(TILT_DEG, MAX_TILT), 0, 180); }
int shakeAngle() { return constrain(REST_ANGLE + TILT_DIR * min(TILT_DEG + SHAKE_DEG, MAX_TILT), 0, 180); }

void moveSmoothMs(int target, int stepMs) {
  target = constrain(target, 0, 180);
  if (currentAngle < 0) { servoWrite(target); delay(500); return; }
  int dir = (target > currentAngle) ? 1 : -1;
  while (currentAngle != target) {
    int next = currentAngle + dir * STEP_DEG;
    if ((dir > 0 && next > target) || (dir < 0 && next < target)) next = target;
    servoWrite(next);
    delay(stepMs);
  }
}

void burstOnce() {
  int tilt = tiltAngle();
  int shakeTo = shakeAngle();                          // peak of the shake: TILT_DEG + SHAKE_DEG (capped at MAX_TILT)
  moveSmoothMs(tilt, STEP_MS);                         // tip forward: the heap passes its natural slope
  delay(HOLD_MS);
  for (int i = 0; i < SHAKES; i++) {                   // shake: kibble walks off the front edge
    moveSmoothMs(shakeTo, SHAKE_STEP_MS);
    moveSmoothMs(tilt, SHAKE_STEP_MS);
  }
  moveSmoothMs(REST_ANGLE, STEP_MS);                   // level again: the flow stops by itself
  delay(SETTLE_MS);
}

// Dispense while the button on `pin` is held: tip, shake until released, back to level.
void dispenseWhileHeld(int pin) {
  digitalWrite(LED_PIN, LOW);
  Serial.println("Dispensing while the button is held...");
  int tilt = tiltAngle();
  int shakeTo = shakeAngle();
  moveSmoothMs(tilt, STEP_MS);
  delay(HOLD_MS);
  unsigned long t0 = millis();
  int n = 0;
  while (n < MIN_SHAKES || (digitalRead(pin) == LOW && millis() - t0 < MAX_HOLD_MS)) {
    moveSmoothMs(shakeTo, SHAKE_STEP_MS);
    moveSmoothMs(tilt, SHAKE_STEP_MS);
    n++;
  }
  moveSmoothMs(REST_ANGLE, STEP_MS);                   // level again: the flow stops by itself
  delay(SETTLE_MS);
  servoOff();
  digitalWrite(LED_PIN, HIGH);
  Serial.printf("Done (%d shakes).\n", n);
}

void dispenseOnce() {
  digitalWrite(LED_PIN, LOW);                          // LED on while dispensing
  Serial.println("Dispensing...");
  for (int n = 0; n < PORTIONS; n++) burstOnce();
  servoOff();
  digitalWrite(LED_PIN, HIGH);
  Serial.println("Done.");
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length()) {
        if (line == "r") { moveSmooth(REST_ANGLE); Serial.println("At REST (level)"); }
        else if (line == "t") { moveSmooth(tiltAngle()); Serial.println("Tilted"); }
        else if (line == "c") { dispenseOnce(); }
        else if (line == "a") { autoMode = !autoMode; Serial.printf("Automatic mode %s\n", autoMode ? "ON" : "OFF"); }
        else if (line == "w") { scaleReport(); }
        else if (line == "z") { scaleZero(); }
        else if (line.startsWith("k")) { scaleCalibrate(line.substring(1).toFloat()); }
        else {
          int a = line.toInt();
          moveSmooth(a);
          Serial.printf("At %d deg (servo stays powered)\n", currentAngle);
        }
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(SIDE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  scaleBegin();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  PWM_ATTACH();
  moveSmooth(REST_ANGLE);                      // start level
  delay(300);
  servoOff();

  Serial.println();
  Serial.println("Cat feeder v3 - automatic mode ON. Button: short press = one burst, hold 2 s = tare (empty bowl).");
  Serial.println("Serial: angle 0-180, r / t / c, a (auto on/off), w (weight), z (zero), k <grams> (calibrate)");
  if (scaleFactor == 0) Serial.println("Scale NOT calibrated yet: automatic feeding is off until you send z, then k <grams>.");
}

// Debounced buttons: pressed(i) returns true once per press (on the press itself)
bool pressed(int i) {
  bool r = digitalRead(buttons[i].pin);
  if (r != buttons[i].lastRead) {            // input changed: restart the stability timer
    buttons[i].lastRead = r;
    buttons[i].lastChange = millis();
  }
  if (millis() - buttons[i].lastChange > 40 && r != buttons[i].stable) {   // stable for 40 ms
    buttons[i].stable = r;
    return (r == LOW);
  }
  return false;
}

void waitRelease(int i) {                    // ignore a held button, and re-arm the debounce
  while (digitalRead(buttons[i].pin) == LOW) delay(10);
  buttons[i].stable = HIGH;
  buttons[i].lastRead = HIGH;
  buttons[i].lastChange = millis();
}

// ---- automatic feeding from the load cell ----
unsigned long burstTimes[MAX_BURSTS_PER_HOUR];   // times of the last automatic bursts (ring buffer)
int burstCount = 0;
unsigned long emptySince = 0;                     // 0 = bowl not empty
unsigned long waitUntil = 0;
bool mealRunning = false;
bool manualMeal = false;                          // meal started with the button: not limited by the hourly cap
int mealBursts = 0;

bool capReached() {                               // MAX_BURSTS_PER_HOUR bursts already in the last 60 min?
  if (burstCount < MAX_BURSTS_PER_HOUR) return false;
  unsigned long oldest = burstTimes[burstCount % MAX_BURSTS_PER_HOUR];
  return millis() - oldest < 3600000UL;
}

void autoBurst() {
  dispenseOnce();
  burstTimes[burstCount % MAX_BURSTS_PER_HOUR] = millis();
  burstCount++;
  mealBursts++;
  scaleFlush();                                   // readings taken while the servo moved are not valid
  waitUntil = millis() + REFILL_WAIT_MS;
}

void autoFeed() {
  scalePoll();                                    // takes one HX711 sample when one is ready (never blocks)
  if (scaleFactor == 0) return;
  if (!autoMode && !mealRunning) return;           // a meal started with the button still finishes
  unsigned long now = millis();
  if ((long)(now - waitUntil) < 0) return;        // still waiting after the last burst
  float g;
  if (!scaleGrams(g)) return;                     // not enough fresh samples yet (or HX711 silent)
  if (g < BOWL_GONE_GRAMS || g > TOO_HEAVY_GRAMS) { emptySince = 0; return; }   // no bowl, or the cat is on it

  if (mealRunning) {
    if (g >= TARGET_GRAMS) { Serial.printf("Meal done: %.0f g in the bowl after %d bursts.\n", g, mealBursts); mealRunning = false; manualMeal = false; return; }
    if (mealBursts >= MAX_BURSTS_PER_MEAL) { Serial.printf("Meal stopped: only %.0f g after %d bursts (hopper empty or jammed?).\n", g, mealBursts); mealRunning = false; manualMeal = false; waitUntil = now + 600000UL; return; }
    if (!manualMeal && capReached()) return;
    Serial.printf("%.0f g -> burst %d\n", g, mealBursts + 1);
    autoBurst();
    return;
  }

  if (g >= MIN_GRAMS) { emptySince = 0; return; }  // enough kibble left
  if (emptySince == 0) { emptySince = now; return; }
  if (now - emptySince < BOWL_EMPTY_MS) return;
  if (capReached()) {
    static unsigned long lastMsg = 0;
    if (now - lastMsg > 60000UL) { Serial.println("Bowl empty but hourly cap reached - waiting."); lastMsg = now; }
    return;
  }
  Serial.printf("Bowl empty (%.0f g) -> meal starts\n", g);
  mealRunning = true; manualMeal = false; mealBursts = 0; emptySince = 0;
  autoBurst();
}

bool weighNow(float &g) {                          // current kibble weight; false if not calibrated or HX711 silent
  if (scaleFactor == 0) return false;
  if (scaleGrams(g)) return true;
  long raw;
  if (!scaleFreshRaw(raw)) return false;
  g = (raw - scaleOffset) / scaleFactor;
  return true;
}

void blinkLed(int n) {
  for (int k = 0; k < n; k++) {
    digitalWrite(LED_PIN, LOW);  delay(150);
    digitalWrite(LED_PIN, HIGH); delay(150);
  }
}

// Short press -> one burst. Long press -> tare with the empty bowl (as soon as LONG_PRESS_MS is reached).
void handleButton(int i) {
  unsigned long t0 = millis();
  while (digitalRead(buttons[i].pin) == LOW) {
    if (millis() - t0 >= LONG_PRESS_MS) {
      Serial.printf("%s button: long press -> tare\n", buttons[i].name);
      digitalWrite(LED_PIN, LOW);                  // LED on while weighing
      scaleZero();
      digitalWrite(LED_PIN, HIGH);
      blinkLed(3);
      return;
    }
    delay(10);
  }
  float g;
  if (!weighNow(g)) {                              // no usable scale: just one burst, as before
    Serial.printf("%s button: short press -> one burst (scale not ready)\n", buttons[i].name);
    dispenseOnce();
    scaleFlush();
    return;
  }
  if (g < BOWL_GONE_GRAMS) { Serial.printf("%s button: no bowl on the plate (%.0f g) -> nothing\n", buttons[i].name, g); blinkLed(2); return; }
  if (g >= TARGET_GRAMS) { Serial.printf("%s button: bowl already holds %.0f g -> nothing\n", buttons[i].name, g); blinkLed(1); return; }
  Serial.printf("%s button: %.0f g in the bowl -> filling up to %.0f g\n", buttons[i].name, g, TARGET_GRAMS);
  mealRunning = true; manualMeal = true; mealBursts = 0; emptySince = 0;
  autoBurst();                                     // first burst now; autoFeed() does the rest
}

void loop() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    if (pressed(i)) {
      handleButton(i);
      waitRelease(i);
    }
  }

  autoFeed();
  handleSerial();
  delay(5);
}
