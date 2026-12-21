/*
  Cat feeder v4 (build 2) - tilting shelf dispenser + LOAD CELL scale, battery powered
  WEMOS LOLIN32 Lite + one 18650 + MG90S servo + HX711 + 22 mm button with red LED + piezo buzzer
  -----------------------------------------------------------------------------------------------
  Same feeding logic as feeder_v3 (build 1). New in v4:
    - LOLIN32 Lite pins (DIY PCB pcb/feeder_pcb_*), single side button (the Lite has no BOOT button)
    - long press (tare) -> the buzzer beeps when the zero is saved (3 low beeps if the HX711 does not answer)
    - battery voltage read through R2/R3 (100k/100k) on GPIO36; below LOW_BAT_MV the button's red LED
      flashes every 5 s, slower (10 s) as it gets emptier, until it is charged again (plug USB into the back of the feeder)
    - light sleep between scale readings when idle, to make the 18650 last longer
      (it stays awake for 5 min after power-up and after any Serial command, so the Serial Monitor works)

  At rest the shelf is level: kibble forms a small heap under the lip and stops by itself.
  A spring holds the shelf level whenever the servo is off (fail-safe).

  AUTOMATIC: kibble below MIN_GRAMS for BOWL_EMPTY_MS -> a meal starts: one burst, wait REFILL_WAIT_MS, weigh,
  again until TARGET_GRAMS is reached (max MAX_BURSTS_PER_MEAL). Nothing is dispensed when the bowl is missing,
  the cat is on the plate, the scale is not calibrated or the HX711 does not answer.
  Safety cap: at most MAX_BURSTS_PER_HOUR automatic bursts in any 60 min.
  HOPPER EMPTY: EMPTY_BURSTS bursts in a row adding < 1 g, or LOW_BURSTS adding < BURST_MIN_G -> the button LED stays ON and no automatic meal starts;
  refill the hopper and press the button (LED off, the bowl is filled).
  The tilt angle calibrates itself: it starts small (PEAK_START) and goes up / down after each burst so that
  one burst adds BURST_MIN_G..BURST_MAX_G (depends on the kibble and the spring). Learnt value saved in flash.
  SIDE BUTTON:
    short press  -> fill the bowl up to TARGET_GRAMS now (1 short beep = already full, 2 = no bowl)
    long press   -> TARE with the EMPTY bowl on the plate: beep when saved
    3 quick presses -> DEEP SLEEP (falling beep): nothing is dispensed, almost no current.
                       One press wakes it (rising beep): it restarts as at power-up (automatic mode ON).

  ONE-TIME CALIBRATION (Serial Monitor, 115200 baud, line ending = Newline). Saved in flash.
    1. empty bowl on the plate -> z      2. known weight in the bowl -> k 200      3. w to read the weight

  Wiring (DIY PCB, see pcb/feeder_pcb_connected.png)
    servo S -> GPIO 27, servo + -> battery +, servo - -> GND (C1 1000 uF across + and - on the PCB)
    button switch: GPIO 4 and GND          button red LED: GPIO 13 -> R1 68 ohm -> LED+, LED- -> GND
    piezo buzzer BZ1 (22 mm): GPIO 25 and GND      battery: R2 100k from battery + to GPIO 36, R3 100k to GND
    HX711: VCC -> 3V3, GND, DT -> GPIO 18, SCK -> GPIO 17
    Load cell -> HX711: red E+, black E-, white A-, green A+ (weight goes DOWN when you add kibble: swap white/green)

  Serial commands
    angle 0..180 -> go there and hold      r / t / c -> rest / tilted / one burst
    a -> automatic mode on/off   w -> weight   z -> zero   k <grams> -> calibrate   b -> battery   p -> beep
    s -> deep sleep (same as 3 presses; a button press wakes it)      l -> restart the tilt learning (PEAK_START), l <deg> -> set it

  Board: "WEMOS LOLIN32 Lite" (esp32:esp32:lolin32-lite). Works with the ESP32 Arduino core 2.x and 3.x+.
*/
#include <Preferences.h>
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"


// ---------------- settings ----------------
const int SERVO_PIN       = 27;   // servo signal
const int SIDE_BUTTON_PIN = 4;    // 22 mm side button, between GPIO 4 and GND (LOW when pressed)
const int BTN_LED_PIN     = 13;   // red LED in the button (HIGH = on), through R1
const int BUZZER_PIN      = 25;   // passive piezo BZ1, 22 mm
const int VBAT_PIN        = 36;   // VP: battery voltage through the 100k/100k divider
const int LED_PIN         = 22;   // on-board blue LED of the LOLIN32 Lite (LOW = on)

int REST_ANGLE = 96;          // shelf level, lever resting on its stop (mount the horn at 90 deg)
int TILT_DIR   = -1;          // +1 or -1: which way tips the shelf FORWARD (front edge down)
// SELF-CALIBRATING TILT: the shake peak (peakDeg) is learnt from the weight each automatic burst adds.
// It starts small and moves by PEAK_STEP so each burst gives BURST_MIN_G..BURST_MAX_G (small increments).
// The base tilt (hold before shaking) is half the peak. peakDeg is saved in flash; 'l' restarts the learning.
const int PEAK_START = 14;    // first peak tilt (deg) after flashing / 'l'
const int PEAK_MIN   = 8;
const int MAX_TILT   = 40;    // never tip further than this
const int PEAK_STEP  = 2;     // change per burst (x2 when a burst gave almost nothing)
const float BURST_MIN_G = 3;  // less than this per burst -> tip further next time
const float BURST_MAX_G = 8;  // more than this per burst -> tip less next time
int peakDeg = PEAK_START;

const int SERVO_MIN_US = 400;   // pulse for 0 deg
const int SERVO_MAX_US = 2400;  // pulse for 180 deg

const int STEP_DEG      = 1;    // small steps
const int STEP_MS       = 12;   // ms per step when tilting / returning
const int SHAKE_STEP_MS = 6;    // faster steps while shaking
const int SHAKES        = 8;    // shakes per burst (more shakes = bigger portion)
const int HOLD_MS       = 300;  // pause tilted before shaking
const int SETTLE_MS     = 400;  // pause after returning level
const int PORTIONS      = 1;    // bursts per automatic trigger
const unsigned long LONG_PRESS_MS = 2000; // hold the button this long to tare instead of dispensing
const unsigned long TAP_GAP_MS = 500;     // max gap between the presses of a triple press (deep sleep)

const int HX_DT_PIN    = 18;    // HX711 DT  (data)
const int HX_SCK_PIN   = 17;    // HX711 SCK (clock)
const float MIN_GRAMS    = 40;    // start a meal when less kibble than this is left in the bowl
const float TARGET_GRAMS = 70;    // dispense until the bowl holds this much
const float BOWL_GONE_GRAMS = -40.0;   // reading below this = the bowl is not on the plate: never dispense
const float TOO_HEAVY_GRAMS = 600.0;   // reading above this = the cat (or a hand) is on the plate: wait
const unsigned long BOWL_EMPTY_MS  = 8000;    // the bowl must stay "empty" this long before a meal starts
const unsigned long REFILL_WAIT_MS = 5000;    // after a burst: let kibble land, then weigh again
const int MAX_BURSTS_PER_MEAL = 16;           // give up after this many bursts without reaching the target
const int MAX_BURSTS_PER_HOUR = 32;           // safety cap for automatic bursts
const int EMPTY_BURSTS = 4;                   // this many bursts in a row adding < 1 g = HOPPER EMPTY,
const int LOW_BURSTS   = 8;                   // or this many in a row adding < BURST_MIN_G (only crumbs left):
                                              // button LED on steadily, no automatic meal until a button press
bool autoMode = true;

// battery
const float VBAT_DIVIDER = 2.0;         // R2 = R3 = 100k
float VBAT_CAL = 1.00;                  // fine correction: multimeter reading / 'b' reading
const int LOW_BAT_MV = 3450;            // below this (at rest) the red LED starts flashing
const int OK_BAT_MV  = 3600;            // ... and stops again above this (after charging)
const unsigned long VBAT_EVERY_MS = 20000;
// low battery: the button LED (used only for this and, steady, for "hopper empty") flashes slower as the battery gets emptier:
// every 5 s at LOW_BAT_MV, every 10 s at EMPTY_BAT_MV and below (linear in between)
const int EMPTY_BAT_MV = 3200;
const unsigned long LOW_FLASH_FAST_MS = 5000, LOW_FLASH_SLOW_MS = 10000, LOW_FLASH_ON_MS = 150;

// power saving
const bool LIGHT_SLEEP = true;          // false = always awake (draws ~10x more)
const unsigned long SLEEP_MS = 100;     // one HX711 sample per wake-up (it converts at 10 per second)
const unsigned long AWAKE_AFTER_SERIAL_MS = 300000;   // stay awake 5 min after power-up / any Serial input

// buzzer
const int BEEP_HZ = 2700;               // most 22 mm piezos are loudest around 2.5-4 kHz
// ------------------------------------------

const int PWM_FREQ = 50;        // servo: 50 Hz = 20 ms period
const int PWM_BITS = 14;        // 0..16383
const int PWM_CH   = 0;         // servo LEDC channel (timer 0)
const int BUZ_CH   = 2;         // buzzer LEDC channel (timer 1: its frequency changes without touching the servo)

int currentAngle = -1;

// LEDC API changed between ESP32 Arduino core 2.x and 3.x
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH()   ledcAttachChannel(SERVO_PIN, PWM_FREQ, PWM_BITS, PWM_CH)
  #define PWM_WRITE(d)   ledcWrite(SERVO_PIN, (d))
  #define BUZ_ATTACH()   ledcAttachChannel(BUZZER_PIN, BEEP_HZ, 8, BUZ_CH)
  #define BUZ_TONE(f)    ledcWriteTone(BUZZER_PIN, (f))
#else
  #define PWM_ATTACH()   do { ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS); ledcAttachPin(SERVO_PIN, PWM_CH); } while (0)
  #define PWM_WRITE(d)   ledcWrite(PWM_CH, (d))
  #define BUZ_ATTACH()   do { ledcSetup(BUZ_CH, BEEP_HZ, 8); ledcAttachPin(BUZZER_PIN, BUZ_CH); } while (0)
  #define BUZ_TONE(f)    ledcWriteTone(BUZ_CH, (f))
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

// ---------------- buzzer + button LED ----------------
void beep(int ms, int hz = BEEP_HZ) {
  BUZ_TONE(hz);
  delay(ms);
  BUZ_TONE(0);
}

void beeps(int n, int ms, int hz) {
  for (int k = 0; k < n; k++) { beep(ms, hz); delay(90); }
}

bool lowBattery = false;
bool hopperEmpty = false;      // set after EMPTY_BURSTS empty bursts; cleared by a button press or a burst that gives kibble

void btnLed(bool on) {
  digitalWrite(BTN_LED_PIN, on ? HIGH : LOW);
}

void feedbackBeeps(int n) {    // short-press feedback (the button LED only signals a low battery)
  beeps(n, 80, BEEP_HZ);
}

// ---------------- battery ----------------
int vbatMv = 0;
unsigned long vbatLast = 0;

int readVbatMv() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(VBAT_PIN);
  return (int)(s / 16 * VBAT_DIVIDER * VBAT_CAL);
}

void batteryPoll(bool force = false) {
  if (!force && millis() - vbatLast < VBAT_EVERY_MS && vbatLast != 0) return;
  vbatLast = millis();
  vbatMv = readVbatMv();
  if (!lowBattery && vbatMv < LOW_BAT_MV) { lowBattery = true; Serial.printf("Battery LOW: %d mV - charge it (USB at the back).\n", vbatMv); }
  if (lowBattery && vbatMv > OK_BAT_MV) { lowBattery = false; btnLed(false); Serial.printf("Battery OK again: %d mV\n", vbatMv); }
}

void lowBatteryFlash() {       // non-blocking: a short red flash once a second while the battery is low
  if (hopperEmpty) { btnLed(true); return; }      // steady LED = hopper empty (has priority)
  if (!lowBattery) return;
  static unsigned long lastFlash = 0;
  int mv = constrain(vbatMv, EMPTY_BAT_MV, LOW_BAT_MV);
  unsigned long every = map(mv, LOW_BAT_MV, EMPTY_BAT_MV, LOW_FLASH_FAST_MS, LOW_FLASH_SLOW_MS);
  unsigned long now = millis();
  if (now - lastFlash >= every) lastFlash = now;
  btnLed(now - lastFlash < LOW_FLASH_ON_MS);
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
  if (!scaleFreshRaw(raw)) { Serial.println("HX711 does not answer: check VCC, GND, DT (GPIO 18), SCK (GPIO 17)."); return; }
  if (scaleFactor == 0) Serial.printf("raw %ld (not calibrated: send z with the empty bowl, then k <grams>)\n", raw);
  else Serial.printf("%.1f g   (raw %ld)\n", (raw - scaleOffset) / scaleFactor, raw);
}

bool scaleZero() {
  long raw;
  if (!scaleFreshRaw(raw)) { Serial.println("HX711 does not answer."); return false; }
  scaleOffset = raw; prefs.putLong("offset", scaleOffset);
  Serial.printf("Zero set with the empty bowl (raw %ld).\n", raw);
  return true;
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

// ---------------- servo moves ----------------
void moveSmoothMs(int target, int stepMs) {
  target = constrain(target, 0, 180);
  if (currentAngle < 0) { servoWrite(target); delay(600); return; }   // first move after power-up: position unknown
  int dir = (target > currentAngle) ? 1 : -1;
  while (currentAngle != target) {
    int next = currentAngle + dir * STEP_DEG;
    if ((dir > 0 && next > target) || (dir < 0 && next < target)) next = target;
    servoWrite(next);
    delay(stepMs);
  }
}

void moveSmooth(int target) { moveSmoothMs(target, STEP_MS); }

int tiltAngle()  { return constrain(REST_ANGLE + TILT_DIR * min(peakDeg / 2, MAX_TILT), 0, 180); }
int shakeAngle() { return constrain(REST_ANGLE + TILT_DIR * min(peakDeg, MAX_TILT), 0, 180); }

void burstOnce() {
  int tilt = tiltAngle();
  int shakeTo = shakeAngle();                          // peak of the shake: peakDeg (learnt, capped at MAX_TILT)
  moveSmoothMs(tilt, STEP_MS);                         // tip forward: the heap passes its natural slope
  delay(HOLD_MS);
  for (int i = 0; i < SHAKES; i++) {                   // shake: kibble walks off the front edge
    moveSmoothMs(shakeTo, SHAKE_STEP_MS);
    moveSmoothMs(tilt, SHAKE_STEP_MS);
  }
  moveSmoothMs(REST_ANGLE, STEP_MS);                   // level again: the flow stops by itself
  delay(SETTLE_MS);
}

void dispenseOnce() {
  digitalWrite(LED_PIN, LOW);                          // on-board LED on while dispensing
  Serial.printf("Dispensing (peak tilt %d deg)...\n", peakDeg);
  for (int n = 0; n < PORTIONS; n++) burstOnce();
  servoOff();
  digitalWrite(LED_PIN, HIGH);
  Serial.println("Done.");
}

// ---------------- deep sleep (3 presses) ----------------
// Servo line LOW and HX711 powered down (SCK HIGH) are held during sleep; GPIO 4 LOW (button) wakes it.
// Waking from deep sleep = a reset: setup() runs again and plays the wake beep instead of the hello beep.
void goToDeepSleep() {
  Serial.println("Deep sleep - press the button once to wake up.");
  servoOff();
  btnLed(false);
  beep(120, 2700); delay(40); beep(120, 1800); delay(40); beep(220, 1100);   // falling: going to sleep
  while (digitalRead(SIDE_BUTTON_PIN) == LOW) delay(10);                    // a held button would wake it at once
  delay(100);
  Serial.flush();
  pinMode(SERVO_PIN, OUTPUT);  digitalWrite(SERVO_PIN, LOW);
  pinMode(HX_SCK_PIN, OUTPUT); digitalWrite(HX_SCK_PIN, HIGH);              // > 60 us HIGH: HX711 sleeps
  gpio_hold_en((gpio_num_t)SERVO_PIN);
  gpio_hold_en((gpio_num_t)HX_SCK_PIN);
  gpio_hold_en((gpio_num_t)BTN_LED_PIN);
  gpio_deep_sleep_hold_en();
  rtc_gpio_pullup_en((gpio_num_t)SIDE_BUTTON_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)SIDE_BUTTON_PIN);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)SIDE_BUTTON_PIN, 0);
  esp_deep_sleep_start();
}

void releaseSleepPins() {      // first thing in setup(): undo what goToDeepSleep() held
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)SERVO_PIN);
  gpio_hold_dis((gpio_num_t)HX_SCK_PIN);
  gpio_hold_dis((gpio_num_t)BTN_LED_PIN);
  rtc_gpio_deinit((gpio_num_t)SIDE_BUTTON_PIN);
}

// ---------------- Serial ----------------
unsigned long lastSerial = 0;    // 0 = power-up counts as Serial activity

void handleSerial() {
  static String line;
  while (Serial.available()) {
    lastSerial = millis();
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length()) {
        if (line == "r") { moveSmooth(REST_ANGLE); Serial.println("At REST (level)"); }
        else if (line == "t") { moveSmooth(tiltAngle()); Serial.println("Tilted"); }
        else if (line == "c") { dispenseOnce(); }
        else if (line == "a") { autoMode = !autoMode; Serial.printf("Automatic mode %s\n", autoMode ? "ON" : "OFF"); }
        else if (line == "w") { scaleReport(); }
        else if (line == "z") { if (scaleZero()) beep(150); }
        else if (line == "b") { batteryPoll(true); Serial.printf("Battery %d mV (%s)\n", vbatMv, lowBattery ? "LOW" : "ok"); }
        else if (line == "p") { beep(150); }
        else if (line == "s") { goToDeepSleep(); }
        else if (line.startsWith("l")) {           // l = restart learning at PEAK_START, l <deg> = set the learnt angle
          int d = line.substring(1).toInt();
          peakDeg = constrain(d > 0 ? d : PEAK_START, PEAK_MIN, MAX_TILT); prefs.putInt("peak", peakDeg);
          Serial.printf("Learnt peak tilt set to %d deg\n", peakDeg);
        }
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

// ---------------- button ----------------
bool btnStable = HIGH, btnLastRead = HIGH;
unsigned long btnLastChange = 0;

bool pressed() {               // debounced: true once per press (on the press itself)
  bool r = digitalRead(SIDE_BUTTON_PIN);
  if (r != btnLastRead) { btnLastRead = r; btnLastChange = millis(); }
  if (millis() - btnLastChange > 40 && r != btnStable) {
    btnStable = r;
    return (r == LOW);
  }
  return false;
}

void waitRelease() {           // ignore a held button, and re-arm the debounce
  while (digitalRead(SIDE_BUTTON_PIN) == LOW) delay(10);
  btnStable = HIGH;
  btnLastRead = HIGH;
  btnLastChange = millis();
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

bool  burstPending = false;                       // a burst was made: learn from the next valid weighing
float burstFromG = 0;

int lowRun  = 0;                                  // bursts in a row that added < BURST_MIN_G (too little)
int zeroRun = 0;                                  // bursts in a row that added < 1 g (nothing)
int peakBeforeLow = PEAK_START;                   // angle before that run: the last angle that gave a normal portion

// Undo the angle increases made during a run of too-small bursts. Such a run is often a nearly empty hopper
// (kibble trickles out), not a too-small angle: keeping the raised angle would spill kibble after a refill.
void undoLowRun(const char *why) {
  if (lowRun > 0 && peakDeg > peakBeforeLow) {
    Serial.printf("%s: tilt back from %d to %d deg\n", why, peakDeg, peakBeforeLow);
    peakDeg = peakBeforeLow;
    prefs.putInt("peak", peakDeg);
  }
  lowRun = 0;
  zeroRun = 0;
}

// Adapt peakDeg from the grams one burst added, and detect an empty hopper.
void learnTilt(float added) {
  if (added < -2) return;                          // weight went down: the cat ate meanwhile, ignore
  if (added >= 1 && hopperEmpty) { hopperEmpty = false; btnLed(false); }
  if (added >= BURST_MIN_G) {                      // a normal (or big) portion
    if (lowRun >= 3 && added > 2 * BURST_MAX_G) {  // a lot after 3+ too-small bursts: hopper refilled
      Serial.printf("Burst added %.1f g after %d small bursts\n", added, lowRun);
      undoLowRun("Refilled");
      return;
    }
    lowRun = 0;
    zeroRun = 0;
  } else {
    if (lowRun == 0) peakBeforeLow = peakDeg;
    lowRun++;
    zeroRun = (added < 1) ? zeroRun + 1 : 0;
  }
  int old = peakDeg;
  if (added < 1) peakDeg += (zeroRun >= 2 ? 2 : 1) * PEAK_STEP;   // one empty burst can be chance: +2, then +4
  else if (added < BURST_MIN_G) peakDeg += PEAK_STEP;
  else if (added > 3 * BURST_MAX_G) peakDeg -= 3 * PEAK_STEP;      // far too much: back off faster
  else if (added > BURST_MAX_G) peakDeg -= PEAK_STEP;
  peakDeg = constrain(peakDeg, PEAK_MIN, MAX_TILT);
  Serial.printf("Burst added %.1f g at %d deg", added, old);
  if (peakDeg != old) { Serial.printf(" -> next %d deg", peakDeg); prefs.putInt("peak", peakDeg); }
  Serial.println();
  if (zeroRun >= EMPTY_BURSTS || lowRun >= LOW_BURSTS) {   // nothing / only crumbs even when tipping further
    hopperEmpty = true;
    Serial.println("HOPPER EMPTY (or jammed). LED on; refill, then press the button.");
    undoLowRun("Hopper empty");
  }
}

void autoBurst(float gBefore) {
  burstFromG = gBefore;
  burstPending = true;
  dispenseOnce();
  burstTimes[burstCount % MAX_BURSTS_PER_HOUR] = millis();
  burstCount++;
  mealBursts++;
  scaleFlush();                                   // readings taken while the servo moved are not valid
  waitUntil = millis() + REFILL_WAIT_MS;
  vbatLast = millis();                            // don't read the battery right after the servo pulled on it
}

void autoFeed() {
  scalePoll();                                    // takes one HX711 sample when one is ready (never blocks)
  if (scaleFactor == 0) return;
  if (!autoMode && !mealRunning) return;           // a meal started with the button still finishes
  if (hopperEmpty && !mealRunning) return;         // no automatic meal until the hopper is refilled (button press)
  unsigned long now = millis();
  if ((long)(now - waitUntil) < 0) return;        // still waiting after the last burst
  float g;
  if (!scaleGrams(g)) return;                     // not enough fresh samples yet (or HX711 silent)
  if (g < BOWL_GONE_GRAMS || g > TOO_HEAVY_GRAMS) { emptySince = 0; burstPending = false; return; }   // no bowl, or the cat is on it
  if (burstPending) {
    burstPending = false;
    learnTilt(g - burstFromG);
    if (hopperEmpty) { mealRunning = false; manualMeal = false; return; }
  }

  if (mealRunning) {
    if (g >= TARGET_GRAMS) { Serial.printf("Meal done: %.0f g in the bowl after %d bursts.\n", g, mealBursts); mealRunning = false; manualMeal = false; return; }
    if (mealBursts >= MAX_BURSTS_PER_MEAL) { Serial.printf("Meal stopped: only %.0f g after %d bursts (target not reached, retry in 10 min).\n", g, mealBursts); undoLowRun("Meal stopped"); mealRunning = false; manualMeal = false; waitUntil = now + 600000UL; return; }
    if (!manualMeal && capReached()) return;
    Serial.printf("%.0f g -> burst %d\n", g, mealBursts + 1);
    autoBurst(g);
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
  autoBurst(g);
}

bool weighNow(float &g) {                          // current kibble weight; false if not calibrated or HX711 silent
  if (scaleFactor == 0) return false;
  if (scaleGrams(g)) return true;
  long raw;
  if (!scaleFreshRaw(raw)) return false;
  g = (raw - scaleOffset) / scaleFactor;
  return true;
}

// Short press -> fill to TARGET_GRAMS. Long press -> tare with the empty bowl (beep when saved).
// 3 quick presses -> deep sleep. A single press therefore acts TAP_GAP_MS after it is released.
int countTaps() {              // called right after the first short press was released
  int taps = 1;
  while (taps < 3) {
    delay(30);                                     // debounce the release
    unsigned long t = millis();
    while (digitalRead(SIDE_BUTTON_PIN) == HIGH) { if (millis() - t > TAP_GAP_MS) return taps; delay(5); }
    delay(30);                                     // debounce the press
    taps++;
    while (digitalRead(SIDE_BUTTON_PIN) == LOW) delay(5);
  }
  return taps;
}

void handleButton() {
  unsigned long t0 = millis();
  while (digitalRead(SIDE_BUTTON_PIN) == LOW) {
    if (millis() - t0 >= LONG_PRESS_MS) {
      Serial.println("Button: long press -> tare");
      bool ok = scaleZero();
      if (ok) beep(150);                           // one beep: zero saved
      else beeps(3, 120, 900);                     // three low beeps: HX711 does not answer
      return;
    }
    delay(10);
  }
  int taps = countTaps();
  if (taps >= 3) { Serial.println("Button: 3 presses -> deep sleep"); goToDeepSleep(); }
  if (hopperEmpty) { hopperEmpty = false; btnLed(false); Serial.println("Button: hopper refilled -> LED off"); }
  undoLowRun("Button");                          // never start a meal at an angle raised by empty bursts
  float g;
  if (!weighNow(g)) {                              // no usable scale: just one burst
    Serial.println("Button: short press -> one burst (scale not ready)");
    dispenseOnce();
    scaleFlush();
    return;
  }
  if (g < BOWL_GONE_GRAMS) { Serial.printf("Button: no bowl on the plate (%.0f g) -> nothing\n", g); feedbackBeeps(2); return; }
  if (g >= TARGET_GRAMS) { Serial.printf("Button: bowl already holds %.0f g -> nothing\n", g); feedbackBeeps(1); return; }
  Serial.printf("Button: %.0f g in the bowl -> filling up to %.0f g\n", g, TARGET_GRAMS);
  mealRunning = true; manualMeal = true; mealBursts = 0; emptySince = 0;
  autoBurst(g);                                    // first burst now; autoFeed() does the rest
}

// ---------------- power ----------------
void idleWait() {
  bool awake = !LIGHT_SLEEP || millis() - lastSerial < AWAKE_AFTER_SERIAL_MS
               || digitalRead(SIDE_BUTTON_PIN) == LOW || btnStable == LOW;
  if (awake) { delay(5); return; }
  Serial.flush();
  esp_sleep_enable_timer_wakeup(SLEEP_MS * 1000ULL);
  gpio_wakeup_enable((gpio_num_t)SIDE_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);   // a press wakes it at once
  esp_sleep_enable_gpio_wakeup();
  esp_light_sleep_start();                         // GPIO levels (LEDs, servo line low) are kept while asleep
}

void setup() {
  releaseSleepPins();
  bool wokeByButton = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  setCpuFrequencyMhz(80);                          // plenty for this, and less current
  Serial.begin(115200);
  pinMode(SIDE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(BTN_LED_PIN, OUTPUT);
  btnLed(false);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  analogSetPinAttenuation(VBAT_PIN, ADC_11db);     // 0..~3.1 V on the pin = 0..6.2 V battery
  scaleBegin();
  peakDeg = constrain(prefs.getInt("peak", PEAK_START), PEAK_MIN, MAX_TILT);
  BUZ_ATTACH();
  BUZ_TONE(0);

  PWM_ATTACH();
  moveSmooth(REST_ANGLE);                          // start level
  delay(300);
  servoOff();

  batteryPoll(true);
  if (wokeByButton) {                              // rising beep: awake again
    beep(120, 1100); delay(40); beep(120, 1800); delay(40); beep(220, 2700);
    waitRelease();                                 // the wake-up press must not also fill the bowl
  } else {
    beep(60);                                      // short "hello" beep at power-up
  }
  Serial.println();
  Serial.printf("Cat feeder v4 (LOLIN32 Lite, battery) - automatic mode ON.%s\n", wokeByButton ? " Woke up from deep sleep." : "");
  Serial.println("Button: short press = fill to target, hold 2 s = tare (beep), 3 presses = deep sleep. Red LED flashing = charge the battery.");
  Serial.println("Serial: angle 0-180, r / t / c, a (auto on/off), w (weight), z (zero), k <grams>, b (battery), p (beep), s (deep sleep), l [deg] (restart / set tilt learning)");
  Serial.printf("Battery %d mV, learnt peak tilt %d deg\n", vbatMv, peakDeg);
  if (scaleFactor == 0) Serial.println("Scale NOT calibrated yet: automatic feeding is off until you send z, then k <grams>.");
}

void loop() {
  if (pressed()) {
    btnLed(false);
    handleButton();
    waitRelease();
  }
  autoFeed();
  handleSerial();
  if (!mealRunning) batteryPoll();
  lowBatteryFlash();
  idleWait();
}
