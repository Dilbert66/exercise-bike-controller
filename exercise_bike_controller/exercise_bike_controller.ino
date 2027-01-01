/*
 * ESP32 exercise bike controller: the tension (resistance) motor with calibration and encoder control,
 * plus the wheel speed sensor. Another program (the host) sets the resistance and reads the speed over serial.
 * Arduino-ESP32 core 3.x (uses ledcAttach) and the library NimBLE-Arduino (Tools > Manage Libraries). L293D driver, DC motor + potentiometer feedback.
 *
 * ======================================================================
 *  CONTROL MODE (chosen on the web page; CONTROL_MODE below is only the value for a new board):
 *    CONTROL_FULLSPEED : motor is only ever fully ON, braked, or coasting. Long moves run at full
 *                        speed and brake at a computed point; short moves use timed pulses.
 *                        No PWM at all. Best fit when the motor only runs well at full power.
 *    CONTROL_PWM       : PWM speed control with a PID loop, per-direction minimum duty, coast latch
 *                        and active braking. Worth using if the motor has real usable speed range
 *                        (e.g. higher supply voltage or a lower-drop driver).
 * ======================================================================
 *
 * Wiring:
 *   L293D: GPIO32 -> IN1 (pin 2), GPIO33 -> IN2 (pin 7), GPIO22 -> EN1,2 (pin 1)
 *          OUT1 (3) / OUT2 (6) -> motor, VCC1 (16) -> 5V, VCC2 (8) -> motor supply
 *          GND pins (4,5,12,13) -> common GND with the ESP32
 *          100uF+ across the motor supply, 0.1uF across the motor
 *          Pin 1 must go ONLY to GPIO22 (not also to a supply rail), except in PWM mode with
 *          PWM_ON_INPUTS = 1, where pin 1 may instead be tied high and GPIO22 left unconnected.
 *          Recommended: a 10k resistor from pin 1 (EN) to GND, so the motor cannot twitch while the ESP32 is
 *          starting up or resetting (its pins float during that time).
 *   Pot:   outer legs 3.3V / GND, wiper -> GPIO34 (ADC1 only)
 *   Encoder: CLK(A) -> GPIO18, DT(B) -> GPIO19, SW -> GPIO23, common -> GND
 *   Speed sensor (two wires, reed switch style): one wire -> GPIO 4, the other -> GND
 *     (internal pull-up; add a 4.7k-10k pull-up to 3.3V if the wires are long. No capacitor across the wires: 100 nF gave
 *     false high speeds on this bike, and the firmware already ignores extra pulses)
 *
 * Idle behaviour: with GPIO22 wired to EN the motor COASTS when stopped (EN low). If EN is tied
 * high instead, stopping means both inputs low = the motor is shorted (BRAKE).
 *
 * Usage:
 *   - CALIBRATE from the web page (or send 'c'). Start from mid-range, not an end stop.
 *   - Turn the encoder to move the target up/down inside the calibrated range.
 *   - Click: go to mid-range (or clear a fault).
 *   - Double-click: edit the limits with the encoder. The motor follows the limit being edited, so you
 *     can see where it is. Click = accept (low -> high -> save). Double-click or hold = cancel.
 *   - The hard limits (set on the setup web page) can never be exceeded by calibration or editing.
 *
 * Serial (115200 baud, line ending "Newline"):
 *   c        calibrate
 *   d / d150 direction test (PWM mode: optional duty 30-255): pulses each direction, prints the pot
 *            change, peak speed and start lag. Refuses to run near the ends of the pot track.
 *   p        pot monitor: live pot reading for 15 s with the motor off
 *   v        toggle continuous telemetry (default: prints while moving, quiet once settled)
 *   m        go to mid-range (also clears a fault)
 *   l / h    go to the low / high calibrated limit
 *   s        stop and hold the current position
 *   +5 or 5  simulate 5 encoder clicks clockwise;  -3 = 3 clicks counter-clockwise
 *   t1800    set an absolute target (pot counts, clamped to the calibrated range)
 *   limits   show the three layers of limits: preset hard limits, calibrated extents, working limits
 *   limitsreset   put the working limits back to the calibrated extents
 *   lag      show the learned start-up lags (full-speed mode) and stop corrections (PWM mode); lagreset = clear them
 *
 *  FOR THE HOST SOFTWARE
 *   res N    set the resistance as a percentage of the working range (0 = lowest, 100 = highest).
 *            'res' alone prints the current level. (Works in either direction of the pot: see
 *            RESISTANCE_RISES_WITH_POT.)
 *   host on  machine-readable mode: stops the human-oriented motor telemetry and prints two lines
 *            every HOST_REPORT_MS:
 *              SPD kmh=12.34 ms=3.43 rpm=98.2 trip_m=1234.5 pulses=567
 *              RES level=45 pos=2100 target=2150 fault=0
 *            'host off' returns to the normal output (SPD is then printed once a second while pedalling).
 *   trip     reset the trip distance
 *   ble      show the Bluetooth status
 *   wifi     show the Wi-Fi state;  'wifi off' / 'wifi on' switch it off / on until restart (to test whether the radio disturbs the motor)
 *   wififorget  forget the saved home Wi-Fi
 *
 *  BLUETOOTH (FTMS indoor bike), when ENABLE_BLE_FTMS is 1
 *   Advertises as BLE_DEVICE_NAME. Apps get speed, cadence, distance and elapsed time, and can set the resistance
 *   with the target resistance level command (0..10.0 by default) or in simulation mode: the road grade (opcode 11) or the
 *   target inclination (opcode 03) is converted to resistance (see the FTMS_GRADE_* settings). The app must send
 *   Request Control (00) first. The bike's answer to every request is an INDICATION on the Control Point,
 *   "80 <request> <result>": the app only receives it if it has subscribed to INDICATIONS on that characteristic.
 *   Every request and its answer is also printed on this serial monitor, and 'ble' shows the last one.
 *   The Indoor Bike Data can also carry the resistance level and an ESTIMATED power (setup page, "Apps and
 *   Bluetooth"); changes are also reported in the Fitness Machine Status notifications. Cadence = wheel RPM / WHEEL_REVS_PER_CRANK_REV: set that constant. There is no power
 *   measurement, so apps that require power will not accept the bike as a trainer.
 *   setup    restart into setup mode (the same as holding the button while switching on)
 *
 * FIRST-TIME SETUP (new board or new bike)
 *   1. Switch on. Join the 'Bike-Setup' network and enter your home Wi-Fi.
 *   2. A new bike calibrates itself once at its first start (10 s warning). Optional, for a different bike: open the bike's page (http://bike.local) and press 'Start setup'; confirm at the bike.
 *   3. Check the knob, set the heaviest and then the lightest position (buttons, then the knob), and count 10 pedal turns.
 *   The page also sets button yes/no and the two passwords, and under 'Advanced' the control mode, motor power and braking.
 *   Forgotten passwords: hold the button 10 s while switching on, or send 'passreset' on the serial monitor.
 *   The motor direction, resistance direction, safety limits and speed sensor values are stored on the board; the
 *   constants in this file are only the starting values. 'Factory reset' on the page erases them (Wi-Fi and motor power are kept).
 *
 *  HOME WI-FI AND THE WEB PAGE (ENABLE_WEB 1)
 *   Normal use: the bike joins the home Wi-Fi saved in it and serves a page at http://bike.local (or the address
 *   shown in the log): live speed / cadence / resistance, the safety limits, the settings for apps, recalibration, and
 *   a live LOG of everything the serial monitor shows (with a download button). Bluetooth keeps working at the same
 *   time. The page is only served while the motor is idle, so a slow phone can never hold up the motor control.
 *   Changes to the safety limits and recalibration are only done after they are confirmed AT THE BIKE.
 *   Recalibrating: after the confirmation the bike warns for 10 seconds, then calibrates (no restart). It answers no web
 *   requests while the motor moves.
 *   WEB_PAGE_PASSWORD (empty by default) can protect the page with a password (user name: bike).
 *
 *  SETUP MODE (only the home Wi-Fi is entered here)
 *   The bike makes its own network (SETUP_AP_SSID / SETUP_AP_PASSWORD) with ONE page where the home Wi-Fi name and
 *   password are entered. The bike TESTS them and only saves them once they work. The motor and Bluetooth are off.
 *   It starts when:
 *     - the button is held while switching on (about 1.5 s), or the serial command 'setup' is sent, or
 *     - AUTOMATICALLY at power-on when no home Wi-Fi is saved, or the saved one cannot be joined within
 *       WIFI_BOOT_WAIT_MS (the light blinks while it waits). To ride at once instead: press the button during the
 *       wait or during the automatic setup (knob-only bikes: turn the knob 2 clicks). An automatic setup that is not
 *       used ends by itself after AUTO_SETUP_IDLE_MS, and the bike then rides without waiting for the Wi-Fi.
 *       The page also has "Ride now" and "Bluetooth only, do not ask again" (the latter stops the automatic setup).
 *     A Wi-Fi connection that is lost during use never interrupts a ride: the bike just keeps trying to rejoin.
 *   The light: slow blink = setup mode, fast blink = trying a network / waiting for you at the bike, solid = done.
 *
 *   WITH A BUTTON (KNOB_HAS_BUTTON 1, the default; hold-to-calibrate and double-click need BUTTON_SHORTCUTS 1): edit the
 *   limits with the knob, click = go to mid-range (or clear a fault, or confirm a change asked for on the web page).
 *
 *   WITHOUT A BUTTON (KNOB_HAS_BUTTON 0):
 *     - Enter setup: within BOOT_GESTURE_MS of switching on (the light is on), turn the knob 8 clicks one way,
 *       then 8 clicks back the other way. The knob does nothing else during those seconds.
 *     - Confirm a change on the web page: the page asks for a random number of clicks in a random direction ("turn the
 *       knob 7 clicks to the right") and counts them (the resistance does not move meanwhile).
 *     - A fault is cleared by turning the knob a couple of clicks (or send 'm').
 *     - On-bike limit editing is not available without a button; use the web page or the serial commands
 *       (setmin, setmax, 'e' / 'x').
 */

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>          // esp_reset_reason(): tells us why the board restarted

// BLE (Fitness Machine Service) support can be compiled out with ENABLE_BLE_FTMS 0 (see below).
#define ENABLE_BLE_FTMS_DEFAULT 1

// ======================================================================
// COMPILE-TIME OPTIONS
// ======================================================================
#define CONTROL_FULLSPEED 1
#define CONTROL_PWM       2

#define CONTROL_MODE   CONTROL_PWM    // value for a new board only; change it on the web page ('Advanced')

// PWM mode only. 0: PWM on the ENABLE pin (GPIO22 -> pin 1), inputs are plain direction pins.
//                1: PWM on the two INPUT pins, ENABLE held high (idle = brake).
#define PWM_ON_INPUTS  1

// Bluetooth LE Fitness Machine Service (FTMS): lets apps see speed/cadence and set the resistance.
// 1 = include BLE.  0 = leave BLE out (smaller sketch; serial control only).
#define ENABLE_BLE_FTMS  1

// Home Wi-Fi + web page (settings, live values, live log) and the setup network for entering the Wi-Fi details.
// 1 = include.  0 = leave it out (smaller sketch; Bluetooth and serial only; settings then only change with the serial commands).
#define ENABLE_WEB  1

// Is a push button fitted (wired between PIN_ENC_SW and GND)? It can be the knob's own button or a separate one.
//   0 = turning only. Setup is entered with a turn pattern at power-on, changes on the setup page are confirmed
//       by turning the knob a requested number of clicks, and turning the knob clears a fault.
//   1 = push button: hold at power-on = setup, click = mid-range / confirm a web change (see BUTTON_SHORTCUTS).
#define KNOB_HAS_BUTTON  1
// 0 (recommended): while riding, a button press can only confirm a web page change, clear a fault or go to mid-range,
//                  so an accidental press does nothing lasting. Calibrate from the web page (or send 'c').
// 1: also hold 2 s = calibrate, and double-click = edit the safety limits with the knob.
#define BUTTON_SHORTCUTS 0
// These are chosen on the web page and stored on the board; the values here are only for a new board.
int  controlMode   = CONTROL_MODE;
bool knobHasButton = KNOB_HAS_BUTTON;
bool bikeSetUp     = false;          // the setup wizard has been completed (until then, confirm with the button OR the knob)
bool buttonSeen    = false;          // a button press has been seen since switching on
#define CLEAR_FAULT_HINT (knobHasButton ? "short-press the button" : "turn the knob a couple of clicks")

// Bluetooth library: 1 = NimBLE-Arduino by h2zero (install it once: Arduino IDE > Tools > Manage Libraries; tested with 2.6.1),
// 0 = the one that comes with the ESP32 core. NimBLE leaves about 70 kB more memory free on this bike.
#ifndef BLE_USE_NIMBLE
  #define BLE_USE_NIMBLE 1
#endif

#if ENABLE_BLE_FTMS && BLE_USE_NIMBLE
  #if !__has_include(<NimBLEDevice.h>)
    #error "Please install the library NimBLE-Arduino by h2zero: Arduino IDE > Tools > Manage Libraries. (Or set BLE_USE_NIMBLE to 0.)"
  #endif
  #include <NimBLEDevice.h>        // it defines the names BLEDevice, BLEServer ... as its own
  #define BLE_PROP(p) NIMBLE_PROPERTY::p
#elif ENABLE_BLE_FTMS
  #define BLE_PROP(p) BLECharacteristic::PROPERTY_##p
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLEUtils.h>
  // The standard Arduino BLE library (Bluedroid) does NOT add the notification descriptor (CCCD, 0x2902) by itself:
  // without it, apps such as nRF Connect show no notify/indicate button and cannot subscribe. It is added by hand
  // below (only if it is not already there).
  #ifndef BLE_MANUAL_CCCD
    #define BLE_MANUAL_CCCD 1
  #endif
  #if BLE_MANUAL_CCCD
    #include <BLE2902.h>
  #endif
#endif

#if ENABLE_WEB
  #include <WiFi.h>
  #include <WebServer.h>
  #include <DNSServer.h>
  #include <ESPmDNS.h>             // lets the bike be reached as http://bike.local
#endif

// ======================================================================
// Log: everything the sketch prints goes to the serial monitor AND into a ring buffer that the web page shows
// (and offers as a download). All printing in this sketch goes through BikeLog instead of Serial.
// ======================================================================
const int LOG_RING_BYTES = 12288;        // about 2 minutes of busy output, or much longer when quiet

class LogPort : public Print {
 public:
  void   begin(unsigned long baud) { Serial.begin(baud); }
  int    available()               { return Serial.available(); }
  int    read()                    { return Serial.read(); }
  void   flush()                   { Serial.flush(); }
  size_t write(uint8_t c) override { Serial.write(c); add(&c, 1); return 1; }
  size_t write(const uint8_t* b, size_t n) override { Serial.write(b, n); add(b, n); return n; }

  uint32_t total() const { return total_; }     // bytes ever printed (the web page uses it as a position in the log)

  // Copy up to maxLen bytes of the log starting at position 'from'. If that part has already been overwritten (or the
  // bike restarted since), the copy starts at the oldest byte still held and *gap is set. *nextOut = where to ask next.
  size_t copyFrom(uint32_t from, char* out, size_t maxLen, uint32_t* nextOut, bool* gap) {
    portENTER_CRITICAL(&mux_);
    uint32_t t = total_;
    uint32_t have = (t < (uint32_t)LOG_RING_BYTES) ? t : (uint32_t)LOG_RING_BYTES;
    uint32_t oldest = t - have;
    *gap = false;
    if ((uint32_t)(t - from) > have) { *gap = true; from = oldest; }   // unsigned: a position from before a restart looks huge
    uint32_t avail = t - from;
    size_t n = (avail < maxLen) ? avail : maxLen;
    for (size_t i = 0; i < n; i++) out[i] = ring_[(from + i) % LOG_RING_BYTES];
    *nextOut = from + (uint32_t)n;
    portEXIT_CRITICAL(&mux_);
    return n;
  }

 private:
  void add(const uint8_t* b, size_t n) {
    portENTER_CRITICAL(&mux_);
    for (size_t i = 0; i < n; i++) { ring_[total_ % LOG_RING_BYTES] = (char)b[i]; total_++; }
    portEXIT_CRITICAL(&mux_);
  }
  char     ring_[LOG_RING_BYTES];
  volatile uint32_t total_ = 0;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
LogPort BikeLog;

// ======================================================================
// Types (kept at the top so Arduino's auto-generated prototypes can see them)
// ======================================================================
enum SweepResult { SWEEP_STALLED, SWEEP_LIMIT, SWEEP_TIMEOUT };
enum CtrlState   { ST_IDLE, ST_RUN, ST_PULSE, ST_BRAKE, ST_SETTLE };   // full-speed mode state machine
enum EditMode    { EDIT_NONE, EDIT_LOW, EDIT_HIGH };                    // encoder limit-edit mode
struct FtmsWrite { uint8_t len; uint8_t data[20]; };                    // one Fitness Machine Control Point write
// One setting that can be changed from the setup web page. The table of them is SETTINGS[] below.
struct SettingDef {
  const char* key;       // short name used in flash and by the web page
  const char* label;     // what the user sees
  const char* help;      // plain-language explanation (no quotes or backslashes: it goes into JSON)
  const char* unit;
  int   minV, maxV;      // allowed range
  int*  value;           // the live value
  int   defaultV;        // factory default
  bool  needsButton;     // the change must be confirmed by pressing the button on the bike
  uint8_t group;         // which box of the setup page it appears in (SettingGroup)
};
enum SettingGroup { GROUP_LIMITS = 0, GROUP_APPS = 1 };   // safety limits (confirmed at the bike) / what the apps are told (no confirmation)
enum SettingId { SET_HARD_MIN = 0, SET_HARD_MAX = 1, SET_ALLOW_LOW = 2, SET_ALLOW_HIGH = 3,
                 SET_TRAVEL = 4, SET_BLE_RES = 5, SET_BLE_PWR = 6, SET_PWR_A = 7, SET_PWR_B = 8, SET_RES_SET_MAX = 9, SET_RES_REP_MAX = 10, SET_PWR_TABLE = 11, SET_KNOB_GRADE = 12, SET_GRADE_ADJ = 13 };   // order of SETTINGS[]
enum PendingKind { PEND_LIMITS = 0, PEND_RECAL = 1, PEND_SETUP = 2, PEND_RESET = 3, PEND_OPTS = 4, PEND_TUNE = 5 };                   // what a waiting confirmation is for
struct BikeOptions { int ctrl, minUp, minDn, tauUp, tauDn, btn, pwr; String apPass, webPass; bool webOff; };   // the web page options

// One log line per startup step: how much memory it took and what is left. "Lowest" is the least that was ever free.
void memLog(const char* step) {
  static uint32_t before = 0;
  uint32_t now = ESP.getFreeHeap();
  BikeLog.printf("Memory after %s: %lu bytes free (%+ld), largest block %lu, lowest %lu\n", step, (unsigned long)now,
                before ? (long)now - (long)before : 0L, (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getMinFreeHeap());
  before = now;
}

// ======================================================================
// Pins
// ======================================================================
// Motor driver pins. GPIO 25/26/27 were used before: they are DAC / ADC2 / RTC pads that share circuitry with the
// Wi-Fi radio, and the motor ran at a fraction of its speed once the Wi-Fi had been started. 32, 33 and 22 are ordinary
// pins (32 and 33 are ADC1 pads, which the Wi-Fi radio does not touch; all three are quiet at reset).
const int PIN_MOTOR_A = 32;   // L293D IN1 (pin 2)
const int PIN_MOTOR_B = 33;   // L293D IN2 (pin 7)
const int PIN_ENABLE  = 22;   // L293D EN1,2 (pin 1)
const int PIN_POT     = 34;
const int PIN_ENC_A   = 18;
const int PIN_ENC_B   = 19;
const int PIN_ENC_SW  = 23;

// ======================================================================
// Calibration tuning (both modes)
// ======================================================================
const uint32_t SAMPLE_MS      = 15;      // pot sample period during a sweep
const int      STALL_RANGE    = 20;      // pot moves less than this (peak-to-peak) over STALL_MS = not moving
const uint32_t STALL_MS       = 250;
const uint32_t GRACE_MS       = 1200;    // ignore stall detection this long after starting (direction B can take ~0.6 s to break away)
const uint32_t TIMEOUT_MS     = 25000;   // absolute max per sweep
const int      ADC_GUARD      = 60;      // stop if within this of 0 or 4095 AND heading toward it
const int      END_MARGIN     = 80;      // back off from each end when saving
const int      START_JUMP_COUNTS = 50;   // the pot reading jumps ~15-40 counts when the motor starts; that is not movement
const float    MIN_SWEEP_SPEED = 150.0f; // a sweep that stalls while moving slower than this (counts/s) is reported as a weak motor, not as an end stop
                                         //   (this bike normally runs at 350-450 counts/s at full power). Lower it for a slower motor.
const int      SUSPECT_TRAVEL = 250;     // a sweep that stalls after moving less than this is repeated once (the motor may have been slow to start)
const int      MIN_TRAVEL     = 400;     // smaller total travel = wiring problem
const uint32_t LONG_PRESS_MS  = 2000;    // hold encoder button to calibrate
const uint32_t BRAKE_MS       = 60;      // brake time at the end of sweeps and tests
const bool     SWEEP_DEBUG    = true;    // print the pot reading during sweeps / the direction test

// ----------------------------------------------------------------------
// HARD LIMITS (safety): how far the motor may EVER be driven. These are the factory DEFAULTS; the values in
// use are stored in flash and can be changed from the setup web page (hold the button while switching
// the bike on). Calibration, the saved limits, the encoder edit mode and the serial commands can never go
// past them. Calibration sweeps STOP at them, and stored limits stay the "allowance" (one for each end) inside them so that
// the braking distance after a stop cannot carry the motor past the hard limit.
// ----------------------------------------------------------------------
const int TRAVEL_RANGE_DEFAULT = 2430;          // known travel of the resistance mechanism (pot counts). 0 = calibrate by finding both ends
const int TRAVEL_NUDGE         = 300;           // travel-range calibration: first move up this far, to prove the motor and sensor work
const int TRAVEL_MIN_MOVE      = 150;           // ...and the sweep to the start must then move at least this far
const int HARD_POT_MIN_DEFAULT = 30;            // lowest pot reading the motor may ever be driven toward (+170 allowance = the search stop, 200)
const int HARD_POT_MAX_DEFAULT = 3400;          // highest pot reading the motor may ever be driven toward
// Braking overshoot allowances: how far the motor coasts past a stop point. They differ because the bike coasts
// further going down (measured ~110 counts at the low end) than going up (~30-50 at the high end).
const int ALLOWANCE_LOW_DEFAULT  = 170;         // at the LOW end:  low overshoot ~110, so ~60 counts of margin
const int ALLOWANCE_HIGH_DEFAULT = 80;          // at the HIGH end: high overshoot ~30-50, so ~30-50 counts of margin
const int MIN_LIMIT_SPAN = 200;         // the low and high limits must be at least this far apart
const int LIMIT_STEP = 25;              // pot counts per encoder click when editing limits
const int TUNE_STEP = 75;               // the same in "Fine tune": clearly more than DEADBAND, so that the motor follows every step
const int TUNE_BIG_STEP = 200;          // << and >> on the page
const uint32_t DOUBLE_CLICK_MS = 500;   // two clicks within this = double-click (enters/cancels limit edit)

// PWM-mode calibration speed (ignored in full-speed mode, which always runs at full power)
const int      CAL_SPEED        = 255;
const int      CAL_START_PWM    = 200;
const int      START_BOOST_PWM  = 255;
const uint32_t START_BOOST_MS   = 80;
const uint32_t RAMP_MS          = 300;

// Direction test ('d' command)
const int      DIR_TEST_PWM   = 255;
const uint32_t DIR_TEST_MS    = 1500;

// ======================================================================
// Control tuning (both modes)
// ======================================================================
int POLARITY = +1;                 // +1 / -1: applied inside drive() so that positive always raises the pot reading. Found by the setup wizard
const int   DEADBAND = 50;          // pot counts: inside this we are "at target". Must exceed the smallest step the
                                    //   motor can make plus the ~30-40 count reading shift when it starts/stops
const uint32_t HOLD_EXIT_CONFIRM_MS = 400;   // a settled bike moves again only if the error lasts this long (ignores brief reading dips)
uint32_t holdExitSince = 0;
const float HOLD_AVG_WEIGHT = 0.05f;  // weight of each new reading (every 10 ms) in the average that decides whether a settled bike moves again
const int   DEADBAND_START = 80;    // once holding, only start a new move if the error exceeds this (prevents chatter)
const int   HARD_MARGIN = 25;       // never drive outward past the calibrated limits by more than this
const uint32_t LOOP_MS = 10;

// Speed estimate and braking (the same measured numbers apply to both modes)
const uint32_t VEL_WINDOW_MS  = 100;     // speed measured over this window (single samples are too noisy)
const float    MAX_VEL        = 800.0f;  // clamp on the speed estimate (counts/s)
const uint32_t START_BLANK_MS = 350;     // ignore the speed estimate / arrival check this long after the motor starts
float          BRAKE_TAU_UP   = 0.20f;   // moving UP (spring helps, so it runs on further): brake when error <= speed * tau + BRAKE_MARGIN
float          BRAKE_TAU_DOWN = 0.15f;   // moving DOWN (against the spring). Overshoots: raise the value for that direction. Stops short: lower it
                                         //   (measured braking distance ~40 counts at ~350 counts/s)
const float    BRAKE_MARGIN   = 5.0f;    // extra counts of safety margin
const float    COAST_SPEED    = 120.0f;  // only brake when approaching faster than this (counts/s)

// Encoder
const int STEP_PER_DETENT   = 25;   // pot counts per click when turning slowly. NOTE: the motor only moves when the target is more than DEADBAND (50) away,
                                    //   so the first click or two after a stop change the target but do not move the motor yet; the real accuracy is about DEADBAND.
const uint32_t FAST_TURN_MS = 150;  // clicks that follow the previous click within this time count as fast turning...
const int FAST_TURN_MULT    = 4;    // ...and move the target this many times further (25 x 4 = 100 per click, as before)
const int COUNTS_PER_DETENT = 4;    // quadrature transitions per click (some encoders: 2)
int ENC_DIRECTION           = +1;   // +1 / -1: knob direction, so that clockwise is always 'right'. Set by the setup wizard

// ----------------------------------------------------------------------
// Resistance level mapping (for the 'res N' command)
// ----------------------------------------------------------------------
// true : a HIGHER pot reading means MORE wheel resistance (res 100 -> top of the working range)
// false: a LOWER pot reading means more resistance
bool RESISTANCE_RISES_WITH_POT  = true;   // set by the setup wizard (which saved end is the heavier one)

// ----------------------------------------------------------------------
// Wheel speed sensor (magnet on the wheel, two-wire reed switch)
// ----------------------------------------------------------------------
const int      SENSOR_PIN            = 4;        // sensor wire 1 here, wire 2 to GND
const int      SENSOR_EDGE           = FALLING;  // FALLING for a contact to GND; RISING if wired the other way round
const float    WHEEL_CIRCUMFERENCE_M = 5.0f;     // metres of "distance" for each turn of whatever the magnet is on. THIS BIKE: the magnet is on the
                                                 //   CRANK, so this is the distance per PEDAL turn: speed (km/h) = pedal rpm x this x 0.06 (5.0 gives about
                                                 //   24 km/h at 80 rpm). Raise it if speeds feel too slow, lower it if too fast. (A real wheel: its circumference, ~2.1 m.)
const int      MAGNETS_PER_REV       = 1;        // magnets that pass the sensor in one turn (this bike: one magnet, one sensor)
const uint32_t MIN_PULSE_GAP_US      = 30000;    // pulses closer than this are contact bounce/noise (30 ms: still allows 2000 rpm at the sensor)
const uint32_t MOTOR_NOISE_HOLDOFF_US = 300000;   // the motor's switching makes electrical noise that can fake sensor pulses. While the motor runs and for
                                                 //   this long after it stops, a pulse only counts if the bike is already being pedalled and it arrives at a believable spacing
const uint32_t STOP_TIMEOUT_MS       = 5000;     // no pulse for this long = stopped (speed 0), whatever the pedalling speed was. Slowest pedalling that still reads: 12 rpm (3.6 km/h)
const float    OVERDUE_START         = 1.3f;     // a pulse is "overdue" once this many times the last interval have passed with none: the speed then falls
                                                 //   quickly (with the square of how overdue it is) instead of waiting for the timeout
const float    OVERDUE_ZERO          = 2.2f;     // ...and it reads 0 once the pulse is this many times overdue (a rider at 60 rpm reads 0 about 2.2 s after stopping)
const float    SPEED_SMOOTHING       = 0.5f;     // 0..1: weight of each new reading (higher = faster, noisier)
const float    MAX_PLAUSIBLE_MS      = 60.0f;    // readings above this (216 km/h) are treated as noise
const uint32_t HOST_REPORT_MS        = 500;      // report interval in 'host on' mode

// ----------------------------------------------------------------------
// Bluetooth FTMS (exercise bike)
// ----------------------------------------------------------------------
const char*    FIRMWARE_TAG          = "r53";
const char*    BLE_DEVICE_NAME       = "ESP32 Bike";   // the name apps will show
const float    WHEEL_REVS_PER_CRANK_REV = 1.0f;  // cadence = sensor rpm / this. THIS BIKE: the magnet is on the crank, so the sensor already counts pedal turns: leave at 1.0.
                                                 //   (Only if the magnet were on a part that turns faster than the pedals, e.g. a flywheel, would this be larger.)
const uint32_t FTMS_NOTIFY_MS        = 1000;     // how often speed/cadence are sent to the app
const int      FTMS_RES_STEP_X10     = 5;        // advertised resistance step (0.5 level = 2% of the range)

// Extras for apps such as QZ. Each can be changed on the setup page ("Apps and Bluetooth"); these are the factory defaults.
const int  FTMS_REPORT_RESISTANCE_DEFAULT = 1;   // 1 = add the current resistance level to the bike data
const int  FTMS_REPORT_POWER_DEFAULT      = 1;   // 1 = add an ESTIMATED power to the bike data (the bike cannot measure power)
const int  POWER_A_DEFAULT = 50;                 // estimated watts per pedal rpm at 0% resistance, times 100   (50 = 0.50 W/rpm)
const int  POWER_B_DEFAULT = 30;                 // extra watts per pedal rpm for each 1% of resistance, times 1000 (30 = 0.030 W/rpm per %)
const int  POWER_TABLE_DEFAULT = 1;              // 1 = power from the measured Echelon table, 0 = the simple formula above
const int  RES_SET_MAX_DEFAULT    = 100;         // when an app SETS the resistance, this number (in tenths) means 100%: 100 = 10.0
const int  RES_REPORT_MAX_DEFAULT = 100;         // in the bike data, 100% resistance is reported as this number
const int  KNOB_ON_GRADE_DEFAULT  = 1;           // while an app sends the road grade: 1 = turning the knob adds to it, 0 = the app's next grade replaces it
const int  GRADE_ADJUST_MIN = -20, GRADE_ADJUST_MAX = 80;   // range of "My normal for app hills" (% of the range)
const int  FTMS_RESISTANCE_BYTES  = 2;           // width of the resistance field in the bike data: 2 (the standard, signed 16-bit).
                                                 //   Use 1 only if an app mis-reads power or time once resistance is on.

// Simulation mode: the app sends the road grade ("set indoor bike simulation parameters") and the bike
// turns it into resistance. Only the grade is used; the wind speed, rolling-resistance and drag fields
// are accepted and ignored.
const bool     FTMS_ACCEPT_SIM_PARAMS  = true;   // false: answer the simulation command as "not supported"
const float    FTMS_SIM_MIN_CHANGE_PCT = 2.0f;   // ignore grade updates that change the resistance by less than this
                                                 //   (apps send a new grade every second; this keeps the motor still on gentle slopes)
// Road grade -> resistance level (% of the working range). Linear between these points:
const float    FTMS_GRADE_MIN_PCT        = -5.0f;   // this grade or steeper downhill = 0% resistance
const float    FTMS_GRADE_FLAT_LEVEL_PCT = 20.0f;   // resistance at 0% grade
const float    FTMS_GRADE_MAX_PCT        = 15.0f;   // this grade or steeper uphill = 100% resistance

// ----------------------------------------------------------------------
// Setup mode (web page)
// ----------------------------------------------------------------------
const int      PIN_STATUS_LED        = 2;            // blinks in setup mode (the on-board LED on most ESP32 boards)
const char*    SETUP_AP_SSID         = "Bike-Setup"; // the Wi-Fi network name the user connects to (setup mode: only the home Wi-Fi details are entered)
const char*    SETUP_AP_PASSWORD     = "bikesetup";  // 8 or more characters. CHANGE IT, and put it on a label on the bike.
const uint32_t SETUP_HOLD_MS         = 1500;         // hold the button this long while switching on to enter setup
const uint32_t SETUP_CONFIRM_MS      = 60000;        // how long the user has to press the button to confirm a change
const uint32_t SETUP_IDLE_TIMEOUT_MS = 600000;       // leave setup mode after 10 minutes without use
// Home Wi-Fi and the web page (normal mode)
String         apPassword;                           // the two passwords as used (from the board, else the values here)
String         webPassword;
const char*    WEB_HOSTNAME          = "bike";       // the bike's name on the home network: http://bike.local
const char*    WEB_PAGE_PASSWORD     = "";           // "" = open to everyone on the home network. Otherwise the page asks for this password (user name: bike)
const uint32_t WIFI_BOOT_WAIT_MS     = 20000;        // at power-on wait this long for the saved Wi-Fi. If it does not connect, the bike opens the setup network instead
const uint32_t AUTO_SETUP_IDLE_MS    = 180000;       // that automatic setup gives up after 3 minutes without use, and the bike then rides without Wi-Fi
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;      // setup page: how long to try a network the owner has just entered
const uint32_t WIFI_RETRY_MS         = 30000;        // normal mode: if the Wi-Fi is lost, ask it to reconnect this often
// Knob-only bikes (KNOB_HAS_BUTTON 0):
const int      BOOT_GESTURE_CLICKS   = 8;            // power-on gesture: turn the knob this many clicks one way, then this many back
const uint32_t BOOT_GESTURE_MS       = 6000;         // ...within this time of switching on (the knob does nothing else meanwhile)
const int      CONFIRM_CLICKS_MIN    = 5;            // the setup page asks for a random number of clicks in this range...
const int      CONFIRM_CLICKS_MAX    = 9;            // ...in a random direction, to confirm a change
const int      FAULT_CLEAR_CLICKS    = 2;            // after a fault, turning the knob this many clicks clears it

// Fault detection
const uint32_t STALL_FAULT_MS     = 2500;   // driving but pot not moving this long -> fault
const int      STALL_MIN_MOVE     = 3;
const int      WRONG_WAY_COUNTS   = 100;    // moved this far against the drive -> polarity fault
const uint32_t WRONG_WAY_BLANK_MS = 300;    // only judge 'wrong way' this long after a (re)start

// ---------------------------------------------------------------------
// FULL-SPEED mode tuning
// ---------------------------------------------------------------------
const int      PULSE_ZONE          = 150;    // within this many counts of target use timed pulses instead of a full run
const uint32_t LAG_UP_MS           = 650;    // start-up lag when raising the pot reading. Measured ~700 ms in the last tests (earlier 40-800 ms); learned at run time
const uint32_t LAG_DOWN_MS         = 650;    // ...when lowering it (spring opposes). Measured ~600 ms
const float    PULSE_MS_PER_COUNT  = 2.6f;   // run time per pot count (~1 / speed of ~380 counts/s)
const float    PULSE_FREE_COUNTS   = 40.0f;  // counts a pulse covers while accelerating and braking
const uint32_t PULSE_MIN_EXTRA_MS  = 20;     // shortest run time after the start-up lag
const uint32_t PULSE_MAX_MS        = 1500;
const uint32_t BRAKE_HOLD_MS       = 80;     // brake duration after each move
const uint32_t SETTLE_MS           = 250;    // wait after braking before re-evaluating (lets the pot settle)
const bool     HOLD_BRAKE          = false;  // true: keep the motor shorted while idle (resists back-driving)
const int      MAX_DEAD_MOVES      = 8;      // consecutive moves with no pot change -> fault
// The start-up lags above are only starting values: the pulse logic learns them per direction.
const int      WEAK_PULSE_COUNTS   = 15;     // a pulse that moved less than this and left the error outside the deadband was too short
const uint32_t LAG_STEP_MS         = 100;    // a weak pulse: lag estimate goes up by this
const uint32_t LAG_SHRINK_MS       = 50;     // a pulse that overshot: lag estimate goes down by this
const uint32_t LAG_MIN_MS          = 40;
const uint32_t LAG_MAX_MS          = 1000;

// ---------------------------------------------------------------------
// PWM mode tuning
// ---------------------------------------------------------------------
const int PWM_FREQ = 4000;           // keep to a few kHz for the L293D
const int PWM_BITS = 8;
const int MAX_PWM  = 255;            // cap on output (lower for gentler moves)
// Smallest duty that reliably moves the motor, per direction (measured on this motor at 8V):
// up (A, spring helps) creeps ~1.2 s at duty 200 but starts in ~40 ms at 255; down (B) needs ~0.6 s at 255.
int MIN_PWM_UP   = 220;              // values for a new board only ('Advanced' on the web page)
int MIN_PWM_DOWN = 240;
// Scales every motor drive (PWM mode only) to suit the motor supply. 40 is a cautious start for rectified 9 V AC;
// about 85 matched the original equipment on a 7.5 V battery. Changeable on the web page ('Advanced').
int motorPowerPct = 40;
float Kp = 0.40f;                    // PWM per count of error
float Ki = 0.15f;                    // PWM per (count * second)
float Kd = 0.15f;                    // PWM per (count/second), on measured velocity
const float I_LIMIT = 60.0f;
const float I_ZONE  = 150.0f;
const bool     COAST_ON_D_TERM = false;  // false: only the braking distance (BRAKE_TAU) decides when to cut the drive near the target.
                                         //   true: also cut it when the D term outweighs the P term (cuts too early with high MIN_PWM: jerky finish)
const float    STOP_SPEED     = 50.0f;   // coasting ends once the speed estimate falls below this (counts/s)...
const uint32_t COAST_MIN_MS   = 150;     // ...but not before this long
const uint32_t COAST_MAX_MS   = 700;     // and never later than this
const bool     BRAKE_ON_COAST = true;    // short active brake when cutting the drive at speed

// ======================================================================
// State
// ======================================================================
Preferences prefs;
// Three layers of limits, outermost first:
//   1. hard limits (hardPotMin/Max: a setting, changed from the setup web page; narrowed by the two allowances)
//   2. calibrated extents calMin/calMax: what the last calibration measured (inside layer 1)
//   3. working limits potMin/potMax: what the controller uses. setmin/setmax and the encoder edit can
//      move these anywhere inside the calibrated extents. A new calibration resets them to the extents.
int  hardPotMin = HARD_POT_MIN_DEFAULT;                   // the live hard limits (settings, stored in flash)
int  hardPotMax = HARD_POT_MAX_DEFAULT;
int  travelRange = TRAVEL_RANGE_DEFAULT;   // pot counts from the start (low) end to the far end; 0 = find both ends by driving to them
int  allowLow  = ALLOWANCE_LOW_DEFAULT;                     // allowance at the low end
int  allowHigh = ALLOWANCE_HIGH_DEFAULT;                    // allowance at the high end

// What the bike tells apps over Bluetooth (settings; see "Apps and Bluetooth" on the setup page)
int  bleReportRes   = FTMS_REPORT_RESISTANCE_DEFAULT;       // 1 = resistance level in the bike data
int  bleReportPower = FTMS_REPORT_POWER_DEFAULT;            // 1 = estimated power in the bike data
int  pwrA = POWER_A_DEFAULT, pwrB = POWER_B_DEFAULT;        // the simple power formula's two numbers
int  pwrTable = POWER_TABLE_DEFAULT;                          // 1 = use the measured table instead
int  resSetMax = RES_SET_MAX_DEFAULT;                       // resistance number (tenths) an app sends for 100%
int  resRepMax = RES_REPORT_MAX_DEFAULT;                    // resistance number reported to apps at 100%
int  gradeAdjust = 0;                                       // the owner's normal: added to the resistance for every road grade (% of the range). Only used while knobOnGrade is 1
int  knobOnGrade = KNOB_ON_GRADE_DEFAULT;                   // 1 = a knob turn stays, on top of the road grade an app sends

int softMinBound()  { return hardPotMin + allowLow; }   // lowest value a stored limit may have
int softMaxBound()  { return hardPotMax - allowHigh; }   // highest value a stored limit may have
// Where calibration sweeps stop (the bounds above, or the ADC rail guard if that is tighter)
int limitLowStop()  { return (softMinBound() > ADC_GUARD) ? softMinBound() : ADC_GUARD; }
int limitHighStop() { return (softMaxBound() < 4095 - ADC_GUARD) ? softMaxBound() : (4095 - ADC_GUARD); }

int  calMin = softMinBound(), calMax = softMaxBound();
int  potMin = softMinBound(), potMax = softMaxBound();
bool calibrated = false;

volatile int32_t encCount = 0;
volatile uint8_t encState = 0;
int32_t lastDetent = 0;

float target = 0;
float velocity = 0;               // counts per second (filtered)
bool  fault = false;
bool  verbose = false;            // true: telemetry runs continuously even when settled ('v' toggles)
bool  holding = false;            // settled inside the deadband (hysteresis, see DEADBAND_START)
float lastTarget = -1;
EditMode editMode = EDIT_NONE;   // encoder limit-edit mode
int   backupMin = 0, backupMax = 0;   // limits to restore if an edit is cancelled
bool  tuneMode = false;          // "Fine tune" on the web page: a limit edit that may go past the calibrated ends, up to the hard limits
const int TUNED_LOW = 1, TUNED_HIGH = 2;
int   tunedEnds = 0;             // which saved ends were set with "Fine tune" (TUNED_LOW + TUNED_HIGH): a recalibration keeps those
bool  recalKeep = true;          // ...unless the page asked to find the ends again
int   sweepLowStop = 0;          // a sweep down also stops here (0 = only at the preset limit)
float tuneBackTo = 0;            // where the resistance was: it returns there afterwards
uint32_t tuneLastUse = 0;

// full-speed mode
CtrlState state = ST_IDLE;
uint32_t  stateSince = 0;
uint32_t  pulseMs = 0;
int       moveDir = 0;            // +1 / -1 in pot-reading space
int       moveStartPos = 0;
int       deadMoves = 0;
float     moveStartErr = 0;       // |error| when the current move started
bool      moveWasPulse = false;   // current move is a timed pulse (vs a full run)
uint32_t  lagUp = LAG_UP_MS;      // learned start-up lag per direction (see LAG_* constants)
uint32_t  lagDown = LAG_DOWN_MS;
bool      lagDirty = false;       // learned lags changed and are waiting to be saved to flash
uint32_t  lagDirtyAt = 0;
uint32_t  savedLagUp = 0, savedLagDown = 0;   // what is currently in flash (0 = nothing saved)

// wheel speed sensor
portMUX_TYPE speedMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t lastPulseUs  = 0;      // time of the last accepted pulse
volatile uint32_t intervalUs   = 0;      // time between the last two accepted pulses
volatile bool     haveInterval = false;  // intervalUs is valid
volatile uint32_t pulseCount   = 0;      // total accepted pulses
volatile bool     motorOn      = false;  // the motor output is driven (set by drive() / motorBrakeOn())
volatile uint32_t motorOffAtUs = 0;      // when the motor output was last switched off
volatile uint32_t noiseRejected = 0;     // pulses thrown away because they arrived while the motor was switching
int   pulsesPer10Turns = (int)(MAGNETS_PER_REV * WHEEL_REVS_PER_CRANK_REV * 10 + 0.5f);   // sensor pulses in 10 pedal turns (setup wizard)
int   distPerTurnCm    = (int)(WHEEL_CIRCUMFERENCE_M / WHEEL_REVS_PER_CRANK_REV * 100 + 0.5f);   // distance counted for one pedal turn
float DIST_PER_PULSE_M = WHEEL_CIRCUMFERENCE_M / MAGNETS_PER_REV;
float cadenceFromSpeed(float ms) { return ms / (distPerTurnCm / 100.0f) * 60.0f; }
bool  wizardActive = false;            // the setup wizard is running: it alone moves the motor
float    speedMs = 0;                    // current speed in m/s
float    filteredMs = 0;
uint32_t lastCountSeen = 0;
uint32_t curCount = 0;                   // pulse count as of the last updateSpeed()
uint32_t tripBasePulses = 0;
bool     hostMode = false;               // 'host on': machine-readable output for the host software
bool     bootCalMoveToMid = false;       // a calibration just finished at start-up: go to mid-range once start-up is done
bool     setupMode = false;              // this start-up is a setup session (web page), not a normal ride
uint32_t bootWindowEnd = 0;              // knob-only bikes: end of the power-on window in which the setup gesture is watched for
int      faultClicks = 0;                // knob-only bikes: clicks turned since a fault began
float    lastSweepSpeed = 0;             // peak speed of the most recent sweep (counts/s)
String   calReportText = "";             // result of the last calibration started from the setup page (kept in flash)
bool     calReportOk = true;
bool     calReportFresh = false;         // not yet signalled with the light since it was made
int      recalPower = 0;                 // motor power to use (and save) for the recalibration, 0 = no change
bool     recalWaiting = false;           // a confirmed recalibration is counting down (see recalStep())
bool     swallowPress = false;           // this button press was already used (to cancel): ignore it until it is released
char     calNote[360] = "";              // plain-language reason when a calibration does not finish
char     calWarn[240] = "";              // plain-language warning when a calibration finished but looks odd
uint32_t  runWinStart = 0;
int       runWinPos = 0;

// PWM mode
float     integral = 0;
bool      coastLatch = false;
uint32_t  coastSince = 0;
uint32_t  driveStartAt = 0;
bool      wasDriving = false;
int       lastIntended = 0;

// PWM mode: learned stopping error. The position reads low while the motor is powered, and the motor runs on a little after
// power-off, so a move ends beside the spot where it was cut. The error left at rest after each longer move is remembered per
// direction, and the next move that way is cut earlier or later by that much. Saved in flash, and forgotten when the motor settings change.
const float    STOP_CORR_MAX    = 120.0f;  // never correct by more than this (counts)
const float    STOP_LEARN_FAST  = 0.7f;    // share of the remaining error added after each of the first moves...
const float    STOP_LEARN_SLOW  = 0.25f;   // ...and after the later ones, so that one odd stop does not spoil the next
const int      STOP_FAST_MOVES  = 2;       // number of first moves, per direction
const float    STOP_SAME_MISS   = 20.0f;   // two moves in a row missing the same way by more than this: something changed (battery,
                                           //   motor power), so learn fast again
const int      STOP_LEARN_MOVE  = 150;     // only learn from moves at least this long (short ones never reach full speed)
const uint32_t STOP_CHECK_MS    = 300;     // the reading is true again this long after the motor stopped...
const uint32_t STOP_STILL_MS    = 200;     // ...and a move is judged once it has also stood still this long
const uint32_t STOP_CHECK_MAX_MS = 1500;   // ...but no later than this
const float    STOP_EARLY_CUT   = 40.0f;   // just after the start the speed is not known yet: cut the motor this far before the corrected aim
const uint32_t STOP_MIN_RUN_MS  = 120;     // ...but let it run at least this long: a shorter run does not get the mechanism going.
                                           //   After a try that did not move it, the next one may run this much longer, up to START_BLANK_MS
const int      STOP_NO_MOVE     = 15;      // counts: less than this is "did not move"
const int      STOP_EXTRA_MOVES = 1;       // extra corrections allowed for one target if a move ends outside DEADBAND
float     stopCorr[2] = {0, 0};            // [0] = moving down, [1] = up. Positive: the bike came to rest too high
int       stopLearned[2] = {0, 0};         // moves learned from so far, same order
float     stopLastErr[2] = {0, 0};         // where the last such move ended, same order
float     moveCorr = 0;                    // the correction in use for this move
bool      moveOpen = false;                // a move has started and its result has not been judged yet
int       pwmMoveDir = 0;
float     moveFromPos = 0;                 // position at rest before the move
uint32_t  moveCutAt = 0;                   // when the motor was cut (0 = still moving)
uint32_t  moveStillAt = 0;                 // when it was first seen standing still (0 = not yet)
int       extraMoves = 0;
uint32_t  minRunMs = STOP_MIN_RUN_MS;
float     holdErrAvg = 0;                  // averaged error while settled
const uint32_t STOP_SAVE_MS     = 5000;    // save this long after the last move learned from
const float    STOP_SAVE_CHANGE = 5.0f;    // but only a change of at least this much (spares the flash)
float     savedStopCorr[2] = {0, 0};       // what the flash holds, same order
int       savedStopLearned[2] = {0, 0};
uint32_t  stopSettings = 0;                // fingerprint of the motor settings the corrections were learned with
bool      stopDirty = false;               // something new was learned and is waiting to be saved
uint32_t  stopDirtyAt = 0;
uint32_t  winStart = 0;
int       winStartPos = 0;

// Every deliberate restart goes through here so the serial monitor always says why.
void drive(int speed);
void restartNow(const char* why) {
  drive(0);                                  // never restart with the motor still powered
  BikeLog.printf("\nRESTART requested: %s (running for %lu s)\n", why, (unsigned long)(millis() / 1000));
  BikeLog.flush();
  delay(200);
  ESP.restart();
}

// ======================================================================
// Encoder ISR (state-table decoder, bounce tolerant)
// ======================================================================
void IRAM_ATTR encISR() {
  static DRAM_ATTR const int8_t table[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};   // in RAM on purpose
  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);
  encState = ((encState << 2) | (a << 1) | b) & 0x0F;
  encCount += table[encState];
}

// Knob position in whole clicks. The knob rests right at the edge of a click, where one flickering contact would count as a
// click forward and back, many times a second. So a click only counts once the knob is more than half way to the next one,
// and going back takes just as much.
int32_t currentDetent() {
  static int32_t detent = 0;
  const int32_t need = COUNTS_PER_DETENT / 2 + 1;
  noInterrupts();
  const int32_t c = encCount;
  interrupts();
  const int32_t off = c - detent * COUNTS_PER_DETENT;
  if (off >= need)       detent += (off - need) / COUNTS_PER_DETENT + 1;
  else if (-off >= need) detent -= (-off - need) / COUNTS_PER_DETENT + 1;
  return detent;
}

// Wheel speed sensor pulse (interrupt)
volatile bool countingPulses = false;      // the setup wizard is counting pulses, so it may not yet know how many there are per turn

void IRAM_ATTR onPulse() {
  uint32_t now = micros();
  uint32_t dt  = now - lastPulseUs;                       // unsigned maths: safe across the micros() wrap
  // A second pulse soon after a real one (contact bounce as the magnet leaves, or noise) would look like a very short
  // interval, and the speed would then read 0 until the next pulse. So ignore anything faster than 240 pedal rpm.
  uint32_t gap = MIN_PULSE_GAP_US;
  if (!countingPulses && 2500000UL / pulsesPer10Turns > gap) gap = 2500000UL / pulsesPer10Turns;
  if (pulseCount > 0 && dt < gap) return;                  // bounce / noise
  if (motorOn || (uint32_t)(now - motorOffAtUs) < MOTOR_NOISE_HOLDOFF_US) {
    // The motor is (or has just been) switching: its noise can look like sensor pulses. Accept only a pulse that continues a
    // ride already under way, and only at a believable spacing (not much shorter than the last one).
    if (pulseCount == 0 || !haveInterval || dt > STOP_TIMEOUT_MS * 1000UL || dt < intervalUs / 2) { noiseRejected++; return; }
  }

  portENTER_CRITICAL_ISR(&speedMux);
  if (pulseCount > 0 && dt <= STOP_TIMEOUT_MS * 1000UL) {
    intervalUs = dt;
    haveInterval = true;
  } else {
    haveInterval = false;               // first pulse, or first pulse after the wheel had stopped
  }
  lastPulseUs = now;
  pulseCount++;
  portEXIT_CRITICAL_ISR(&speedMux);
}

// ======================================================================
// Hardware helpers
// ======================================================================
int readPot() {
  // 16 readings; the 4 lowest and 4 highest are thrown away and the middle 8 averaged, so single wild readings
  // (the Wi-Fi radio disturbs the ADC while it transmits) do not move the result.
  int v[16];
  for (int i = 0; i < 16; i++) v[i] = analogRead(PIN_POT);
  for (int i = 1; i < 16; i++) { int x = v[i], j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; }
  int sum = 0;
  for (int i = 4; i < 12; i++) sum += v[i];
  return sum / 8;
}

// speed: -255..255. Positive = direction A (raises the pot reading when POLARITY = +1), negative = B.
// FULL-SPEED mode: any non-zero speed means full power in that direction; zero means coast.
void drive(int speed) {
  speed = constrain(speed, -255, 255) * POLARITY;
  if (speed == 0) { if (motorOn) motorOffAtUs = micros(); motorOn = false; }
  else            { motorOn = true; }

  if (controlMode == CONTROL_FULLSPEED) {
    if (speed == 0) {
      digitalWrite(PIN_ENABLE, LOW);               // outputs off (coast)
      digitalWrite(PIN_MOTOR_A, LOW);
      digitalWrite(PIN_MOTOR_B, LOW);
      return;
    }
    digitalWrite(PIN_MOTOR_A, speed > 0 ? HIGH : LOW);
    digitalWrite(PIN_MOTOR_B, speed > 0 ? LOW  : HIGH);
    digitalWrite(PIN_ENABLE, HIGH);
    return;
  }
  speed = speed * motorPowerPct / 100;
#if PWM_ON_INPUTS
  // PWM on the inputs, ENABLE held HIGH. Zero = both inputs LOW = motor shorted (brake).
  if (speed > 0)      { ledcWrite(PIN_MOTOR_A, speed);  ledcWrite(PIN_MOTOR_B, 0); }
  else if (speed < 0) { ledcWrite(PIN_MOTOR_A, 0);      ledcWrite(PIN_MOTOR_B, -speed); }
  else                { ledcWrite(PIN_MOTOR_A, 0);      ledcWrite(PIN_MOTOR_B, 0); }
#else
  // PWM on ENABLE, inputs are plain digital direction pins. Zero = outputs off (coast).
  if (speed == 0) {
    ledcWrite(PIN_ENABLE, 0);
    digitalWrite(PIN_MOTOR_A, LOW);
    digitalWrite(PIN_MOTOR_B, LOW);
    return;
  }
  digitalWrite(PIN_MOTOR_A, speed > 0 ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_B, speed > 0 ? LOW  : HIGH);
  ledcWrite(PIN_ENABLE, abs(speed));
#endif
}

// Apply the active brake (motor terminals shorted). It stays on until the next drive() call.
void motorBrakeOn() {
  motorOn = true;
  if (controlMode == CONTROL_FULLSPEED) {
    digitalWrite(PIN_MOTOR_A, HIGH);
    digitalWrite(PIN_MOTOR_B, HIGH);
    digitalWrite(PIN_ENABLE, HIGH);
    return;
  }
#if PWM_ON_INPUTS
  ledcWrite(PIN_MOTOR_A, 255);
  ledcWrite(PIN_MOTOR_B, 255);
#else
  digitalWrite(PIN_MOTOR_A, HIGH);
  digitalWrite(PIN_MOTOR_B, HIGH);
  ledcWrite(PIN_ENABLE, 255);
#endif
}

// Brake for BRAKE_MS (blocking), then release
void brake() {
  motorBrakeOn();
  delay(BRAKE_MS);
  drive(0);
}

// Reset the controller's internal state (not the target)
void controlReset() {
  state = ST_IDLE;
  stateSince = millis();
  integral = 0;
  coastLatch = false;
  wasDriving = false;
  lastIntended = 0;
  moveOpen = false;
  moveCutAt = 0;
  extraMoves = 0;
  holdErrAvg = 0;
}

void stopMotor() {
  drive(0);
  controlReset();
}

// ======================================================================
// Calibration
// ======================================================================
SweepResult sweep(int direction, int &finalValue) {
  const int dir = (direction >= 0) ? 1 : -1;
  const uint32_t t0 = millis();

  const int v0 = readPot();                 // where this sweep starts
  const int lowStop = max(limitLowStop(), sweepLowStop);
  float peakSpeed = 0;                      // fastest movement seen during this sweep (counts/s)
  lastSweepSpeed = 0;
  uint32_t lastSample = t0;
  int      winMin = v0, winMax = v0;        // pot range seen in the current stall window
  uint32_t stallWinStart = t0;
  int      limitSeen = 0;                   // samples in a row at a preset limit

  BikeLog.printf("  Sweep %s: start pot=%d\n", dir > 0 ? "A" : "B", v0);

  drive(dir * START_BOOST_PWM);             // short kick to break static friction
  delay(START_BOOST_MS);

  while (true) {
    uint32_t now = millis();
    uint32_t elapsed = now - t0;

    int pwm = 255;                          // full-speed mode: always full power
    if (controlMode == CONTROL_PWM) pwm = (elapsed >= RAMP_MS) ? CAL_SPEED : map(elapsed, 0, RAMP_MS, CAL_START_PWM, CAL_SPEED);
    drive(dir * pwm);

    if (now - lastSample >= SAMPLE_MS) {
      lastSample = now;
      int v = readPot();
      if (SWEEP_DEBUG) BikeLog.printf("    t=%lu pot=%d\n", (unsigned long)elapsed, v);

      // Safety 1: reached a PRESET LIMIT (or the ADC rail guard, if tighter).
      // If the sweep STARTED at/beyond that stop point (e.g. resting at the end of travel), it only counts
      // when the reading moves further toward it, so a sweep that starts there and moves away
      // (or is still in its start-up lag) is never cut short.
      bool startedLow  = (v0 <= lowStop);
      bool startedHigh = (v0 >= limitHighStop());
      bool atLow  = (v <= lowStop)  && (!startedLow  || v < v0 - START_JUMP_COUNTS);
      bool atHigh = (v >= limitHighStop()) && (!startedHigh || v > v0 + START_JUMP_COUNTS);
      limitSeen = (atLow || atHigh) ? limitSeen + 1 : 0;
      if (limitSeen >= 2) {                  // one dip in the reading (the Wi-Fi radio) must not pass for the end of the travel
        brake();
        delay(150);                      // let the mechanism come to rest before measuring
        finalValue = readPot();
        return SWEEP_LIMIT;
      }

      // Safety 2: pot barely moved over a whole window = mechanical stall.
      // (Peak-to-peak over a window is much more noise-tolerant than comparing neighbouring samples.)
      if (elapsed <= GRACE_MS) {
        stallWinStart = now; winMin = winMax = v;     // not judging yet
      } else {
        if (v < winMin) winMin = v;
        if (v > winMax) winMax = v;
        if (now - stallWinStart >= STALL_MS) {
          float windowSpeed = (winMax - winMin) * 1000.0f / (float)STALL_MS;
          if (windowSpeed > peakSpeed) peakSpeed = windowSpeed;
          lastSweepSpeed = peakSpeed;
          if (winMax - winMin < STALL_RANGE) {
            brake();
            delay(150);                      // let the mechanism come to rest before measuring
            finalValue = readPot();
            return SWEEP_STALLED;
          }
          stallWinStart = now; winMin = winMax = v;   // moving: start a new window
        }
      }
    }

    // Safety 3: hard timeout
    if (elapsed > TIMEOUT_MS) {
      brake();
      delay(150);                      // let the mechanism come to rest before measuring
      finalValue = readPot();
      return SWEEP_TIMEOUT;
    }
    delay(1);
  }
}

// A sweep that "stalls" after barely moving may just have been slow to start (the motor can take a second or
// more to break away). Try it once more before believing it.
SweepResult sweepChecked(int direction, int &endPos) {
  int start = readPot();
  SweepResult r = sweep(direction, endPos);
  float speed1 = lastSweepSpeed;
  if (r == SWEEP_STALLED && abs(endPos - start) < SUSPECT_TRAVEL) {
    BikeLog.printf("  (the motor moved only %d counts: trying once more in case it was slow to start)\n", abs(endPos - start));
    delay(500);
    int start2 = readPot();
    int end2 = 0;
    SweepResult r2 = sweep(direction, end2);
    if (abs(end2 - start2) > abs(endPos - start)) { r = r2; endPos = end2; speed1 = lastSweepSpeed; }   // it got going this time
  }
  lastSweepSpeed = speed1;
  return r;
}

const char* resultName(SweepResult r) {
  return r == SWEEP_STALLED ? "stalled" : r == SWEEP_LIMIT ? "preset limit" : "TIMEOUT";
}

// Keep the calibrated extents inside the preset hard limits (and far enough apart)
void clampExtents() {
  calMin = constrain(calMin, softMinBound(), softMaxBound() - MIN_LIMIT_SPAN);
  calMax = constrain(calMax, calMin + MIN_LIMIT_SPAN, softMaxBound());
}

// Keep the working limits inside the calibrated extents (and far enough apart)
void clampLimits() {
  potMin = constrain(potMin, calMin, calMax - MIN_LIMIT_SPAN);
  potMax = constrain(potMax, potMin + MIN_LIMIT_SPAN, calMax);
}

void saveLimits() {
  prefs.begin("motorcal", false);
  prefs.putInt("min", potMin);        // working limits
  prefs.putInt("max", potMax);
  prefs.putInt("cmin", calMin);       // calibrated extents
  prefs.putInt("cmax", calMax);
  prefs.putInt("tuned", tunedEnds);
  prefs.end();
}

// ---- learned start-up lags (full-speed mode) are kept in flash so they survive a restart ----
void saveLag() {
  if (lagUp == savedLagUp && lagDown == savedLagDown) return;      // nothing new: avoid needless flash writes
  prefs.begin("motorcal", false);
  prefs.putUInt("lagUp", lagUp);
  prefs.putUInt("lagDown", lagDown);
  prefs.end();
  savedLagUp = lagUp;
  savedLagDown = lagDown;
}

void loadLag() {
  prefs.begin("motorcal", true);
  bool have = prefs.isKey("lagUp") && prefs.isKey("lagDown");
  uint32_t u = 0, d = 0;
  if (have) { u = prefs.getUInt("lagUp"); d = prefs.getUInt("lagDown"); }
  prefs.end();
  if (!have) return;
  lagUp   = constrain(u, LAG_MIN_MS, LAG_MAX_MS);
  lagDown = constrain(d, LAG_MIN_MS, LAG_MAX_MS);
  savedLagUp = lagUp;
  savedLagDown = lagDown;
  BikeLog.printf("Loaded learned start-up lag: up %lu ms, down %lu ms\n", (unsigned long)lagUp, (unsigned long)lagDown);
}

// ---- learned stop corrections (PWM mode) are kept in flash too ----
// Everything that changes how the motor stops: with other settings the learned corrections no longer apply.
uint32_t motorFingerprint() {
  const int v[] = { motorPowerPct, MIN_PWM_UP, MIN_PWM_DOWN, (int)(BRAKE_TAU_UP * 1000.0f + 0.5f), (int)(BRAKE_TAU_DOWN * 1000.0f + 0.5f), POLARITY };
  uint32_t h = 2166136261UL;
  for (int x : v) h = (h ^ (uint32_t)(x + 1000)) * 16777619UL;
  return h;
}

void forgetStops() {
  for (int i = 0; i < 2; i++) { stopCorr[i] = 0; stopLearned[i] = 0; stopLastErr[i] = 0; }
  stopDirty = false;
  stopSettings = motorFingerprint();
}

void saveStops() {
  bool news = false;
  for (int i = 0; i < 2; i++) if (stopLearned[i] != savedStopLearned[i] || fabsf(stopCorr[i] - savedStopCorr[i]) >= STOP_SAVE_CHANGE) news = true;
  if (!news) return;
  prefs.begin("motorcal", false);
  prefs.putInt("stopDn", (int)lroundf(stopCorr[0]));
  prefs.putInt("stopUp", (int)lroundf(stopCorr[1]));
  prefs.putInt("stopNDn", stopLearned[0]);
  prefs.putInt("stopNUp", stopLearned[1]);
  prefs.putUInt("stopSet", stopSettings);
  prefs.end();
  for (int i = 0; i < 2; i++) { savedStopCorr[i] = stopCorr[i]; savedStopLearned[i] = stopLearned[i]; }
  BikeLog.printf("Learned stop corrections saved (up %+.0f, down %+.0f).\n", stopCorr[1], stopCorr[0]);
}

void loadStops() {
  forgetStops();
  prefs.begin("motorcal", true);
  const bool have = prefs.isKey("stopSet");
  const bool same = have && prefs.getUInt("stopSet") == stopSettings;
  if (same) {
    stopCorr[0] = constrain((float)prefs.getInt("stopDn", 0), -STOP_CORR_MAX, STOP_CORR_MAX);
    stopCorr[1] = constrain((float)prefs.getInt("stopUp", 0), -STOP_CORR_MAX, STOP_CORR_MAX);
    stopLearned[0] = constrain(prefs.getInt("stopNDn", 0), 0, STOP_FAST_MOVES);
    stopLearned[1] = constrain(prefs.getInt("stopNUp", 0), 0, STOP_FAST_MOVES);
  }
  prefs.end();
  for (int i = 0; i < 2; i++) { savedStopCorr[i] = stopCorr[i]; savedStopLearned[i] = stopLearned[i]; }
  if (same)      BikeLog.printf("Loaded learned stop corrections: up %+.0f, down %+.0f\n", stopCorr[1], stopCorr[0]);
  else if (have) BikeLog.println("The motor settings have changed: the stop corrections are learned again.");
}

void resetStops() {
  forgetStops();
  prefs.begin("motorcal", false);
  for (const char* k : { "stopDn", "stopUp", "stopNDn", "stopNUp", "stopSet" }) prefs.remove(k);
  prefs.end();
  for (int i = 0; i < 2; i++) { savedStopCorr[i] = 0; savedStopLearned[i] = 0; }
}

void resetLag() {
  lagUp = LAG_UP_MS;
  lagDown = LAG_DOWN_MS;
  lagDirty = false;
  prefs.begin("motorcal", false);
  prefs.remove("lagUp");
  prefs.remove("lagDown");
  prefs.end();
  savedLagUp = 0;
  savedLagDown = 0;
}

// The motor did not (really) move: too little motor power is a likely cause, so say how much is set
void calNotePower() {
  if (controlMode != CONTROL_PWM || motorPowerPct >= 100) return;
  const size_t n = strlen(calNote);
  snprintf(calNote + n, sizeof(calNote) - n, " Motor power is set to %d percent: if the motor hums or does not move, raise it when you recalibrate.", motorPowerPct);
}

// A short move UP proves that the motor and sensor work (otherwise a motor that does not move at all would look exactly like
// one that is already at the start).
bool calibrationMotorCheck() {
  int before = readPot();
  if (before < limitHighStop() - TRAVEL_NUDGE - 200) {
    BikeLog.printf("  Moving up %d counts first, to check the motor (from %d)\n", TRAVEL_NUDGE, before);
    uint32_t t0 = millis();
    int v = before;
    drive(255);
    while (v < before + TRAVEL_NUDGE && v < limitHighStop() && millis() - t0 < 3000) { delay(10); v = readPot(); }
    brake();
    delay(400);
    if (readPot() - before < TRAVEL_MIN_MOVE) {
      BikeLog.printf("  Aborting: the reading went from %d to %d when it should have risen. Check motor power, wiring and POLARITY.\n", before, readPot());
      snprintf(calNote, sizeof(calNote), "The motor did not move the sensor the expected way (from %d to %d). Check the motor power, the wiring and the sensor.", before, readPot());
      calNotePower();
      return false;
    }
  }
  return true;
}

// One end was set with "Fine tune": the calibration found both, but that one stays as it was
bool keepTunedEnd(bool hadCal, int prevMin, int prevMax) {
  if (!hadCal || !recalKeep) tunedEnds = 0;
  if (tunedEnds & TUNED_LOW)  calMin = prevMin;
  if (tunedEnds & TUNED_HIGH) calMax = prevMax;
  clampExtents();
  if (calMax - calMin >= MIN_TRAVEL) return true;
  snprintf(calNote, sizeof(calNote), "With the end you set with Fine tune the range would be too small (%d to %d). Set that end again, or let the bike find both.", calMin, calMax);
  BikeLog.printf("  Aborting: %s\n", calNote);
  return false;
}

// The owner set both ends with "Fine tune": they stay as they are (the calibration cannot feel where the resistance starts to
// change). Only check that the motor and the sensor work, all the way down to the chosen low end but not past it.
bool calibrateKeepEnds(int lowEnd, int highEnd) {
  if (!calibrationMotorCheck()) return false;
  int from = readPot(), lo = 0;
  sweepLowStop = lowEnd;
  SweepResult r = sweepChecked(-1, lo);
  sweepLowStop = 0;
  BikeLog.printf("  Fine-tuned low end %d: %s at %d (peak speed about %.0f counts/s)\n", lowEnd, resultName(r), lo, lastSweepSpeed);
  if (r != SWEEP_LIMIT && from > lowEnd) {
    snprintf(calNote, sizeof(calNote), "The motor stopped at %d, before the low end you set with Fine tune (%d). Check that nothing blocks it. If the mechanism or the sensor was moved, set the ends again with Fine tune.", lo, lowEnd);
    calNotePower();
    BikeLog.println("  Aborting: the fine-tuned low end was not reached.");
    return false;
  }
  calMin = potMin = lowEnd;
  calMax = potMax = highEnd;
  clampExtents();
  clampLimits();
  calibrated = true;
  BikeLog.printf("Calibration OK. The fine-tuned ends are kept: %d .. %d\n", potMin, potMax);
  return true;
}

// Calibration when the travel is known: find only the START (lowest) end; the far end is start + travelRange, so the motor
// is never driven toward it.
bool calibrateFromStart(bool hadCal, int prevMin, int prevMax) {
  if (!calibrationMotorCheck()) return false;

  int from = readPot(), lo = 0;
  SweepResult r = sweepChecked(-1, lo);
  BikeLog.printf("  Start end: %s at %d (peak speed about %.0f counts/s)\n", resultName(r), lo, lastSweepSpeed);
  if (r == SWEEP_TIMEOUT) {
    BikeLog.println("  Aborting: timeout");
    snprintf(calNote, sizeof(calNote), "The motor ran for too long without reaching an end and was stopped. Check the motor and sensor.");
    return false;
  }
  if (from - lo < TRAVEL_MIN_MOVE || (r == SWEEP_STALLED && from - lo > 600 && lastSweepSpeed > 5.0f && lastSweepSpeed < MIN_SWEEP_SPEED)) {
    BikeLog.printf("  Aborting: the motor moved too little or too slowly toward the start (%d to %d).\n", from, lo);
    snprintf(calNote, sizeof(calNote), "The motor moved too little or too slowly toward the start (%d to %d). Check the motor power and wiring.", from, lo);
    calNotePower();
    return false;
  }
  if (r == SWEEP_LIMIT)
    BikeLog.println("  NOTE: the sweep ended at the preset LOW limit, not at a mechanical stop. If that is not the true start, lower the lowest safe position.");
  if (lo < hardPotMin)
    BikeLog.printf("  WARNING: the mechanism coasted to %d, past the preset hard limit %d. Raise the LOW-end stopping allowance by at least %d.\n", lo, hardPotMin, hardPotMin - lo);

  calMin = (r == SWEEP_LIMIT) ? lo : lo + END_MARGIN;
  if (calMin < softMinBound()) calMin = softMinBound();
  int wantedMax = calMin + travelRange;
  calMax = wantedMax;
  clampExtents();
  if (calMax - calMin < MIN_TRAVEL) {
    snprintf(calNote, sizeof(calNote), "The start was found at %d, too close to the highest safe position for a usable range.", calMin);
    BikeLog.printf("  Aborting: %s\n", calNote);
    return false;
  }
  if (calMax < wantedMax) {
    snprintf(calWarn, sizeof(calWarn), "Travel cut short at %d (wanted %d). For the full %d, set Highest safe position to %d or more.",
             calMax, wantedMax, travelRange, wantedMax + allowHigh);
    BikeLog.printf("  WARNING: %s\n", calWarn);
  } else if (hadCal && (prevMax - prevMin) >= MIN_TRAVEL && (calMax - calMin) * 10 < (prevMax - prevMin) * 7) {
    snprintf(calWarn, sizeof(calWarn), "Note: the new range (%d to %d) is much smaller than before (%d to %d).", calMin, calMax, prevMin, prevMax);
    BikeLog.println(calWarn);
  }
  if (!keepTunedEnd(hadCal, prevMin, prevMax)) return false;
  potMin = calMin;
  potMax = calMax;
  saveLimits();
  calibrated = true;
  BikeLog.printf("Calibration OK. Start %d + travel %d: usable range %d .. %d\n", calMin, travelRange, potMin, potMax);
  return true;
}

bool hasSavedCalibration() {
  prefs.begin("motorcal", true);
  bool have = prefs.isKey("min") && prefs.isKey("max");
  prefs.end();
  return have;
}

// The per-bike values found by the setup wizard. A board calibrated by an earlier firmware counts as already set up.
void loadBikeProfile() {
  bool calibratedBefore = hasSavedCalibration();
  prefs.begin("bikecfg", false);
  if (calibratedBefore && !prefs.isKey("wizVer")) {
    prefs.putInt("wizVer", 1);
  }
  POLARITY                  = prefs.getInt("motorPol", 1) < 0 ? -1 : 1;
  ENC_DIRECTION             = prefs.getInt("knobDir", 1) < 0 ? -1 : 1;
  RESISTANCE_RISES_WITH_POT = prefs.getInt("resRises", 1) != 0;
  pulsesPer10Turns          = constrain(prefs.getInt("ppr10", pulsesPer10Turns), 5, 600);
  distPerTurnCm             = constrain(prefs.getInt("distCm", distPerTurnCm), 50, 2000);
  controlMode   = prefs.getInt("ctrl", CONTROL_MODE) == CONTROL_FULLSPEED ? CONTROL_FULLSPEED : CONTROL_PWM;
  knobHasButton = prefs.getInt("knobBtn", KNOB_HAS_BUTTON) != 0;
  MIN_PWM_UP    = constrain(prefs.getInt("minUp", MIN_PWM_UP), 80, 255);
  MIN_PWM_DOWN  = constrain(prefs.getInt("minDn", MIN_PWM_DOWN), 80, 255);
  motorPowerPct = constrain(prefs.getInt("pwr", motorPowerPct), 30, 100);
  BRAKE_TAU_UP   = constrain(prefs.getInt("tauUp", (int)(BRAKE_TAU_UP * 1000.0f + 0.5f)), 0, 600) / 1000.0f;
  BRAKE_TAU_DOWN = constrain(prefs.getInt("tauDn", (int)(BRAKE_TAU_DOWN * 1000.0f + 0.5f)), 0, 600) / 1000.0f;
  apPassword    = prefs.getString("apPass", SETUP_AP_PASSWORD);
  webPassword   = prefs.getString("webPass", WEB_PAGE_PASSWORD);
  bikeSetUp     = prefs.isKey("wizVer");
  prefs.end();
  DIST_PER_PULSE_M = (distPerTurnCm / 100.0f) * 10.0f / pulsesPer10Turns;
}

void passwordReset() {
  prefs.begin("bikecfg", false);
  prefs.remove("apPass");
  prefs.remove("webPass");
  prefs.end();
  apPassword = SETUP_AP_PASSWORD;
  webPassword = WEB_PAGE_PASSWORD;
  BikeLog.println("Passwords are back to the built-in ones.");
}

bool calibrate() {
  if (wizardActive) return false;
  BikeLog.println(controlMode == CONTROL_FULLSPEED ? "Calibration started (full speed)..." : "Calibration started (PWM)...");
  bool hadCal = calibrated;                 // is there a previous calibration to compare with?
  int  prevMin = calMin, prevMax = calMax;
  calibrated = false;
  calNote[0] = 0;
  calWarn[0] = 0;
  stopMotor();

  // Start from inside the preset limits (not at an end stop)
  int startPos = readPot();
  // (with a known travel the bike may already be resting at the start: it moves up first)
  bool atLowEnd  = (travelRange > 0 || (tunedEnds == (TUNED_LOW | TUNED_HIGH) && recalKeep)) ? (startPos < ADC_GUARD) : (startPos < limitLowStop() + 20);
  if (atLowEnd || startPos > limitHighStop() - 20) {
    BikeLog.printf("Pot reads %d: outside or at the edge of the preset limits (%d..%d). "
                  "Move the mechanism toward mid-range first, then calibrate.\n",
                  startPos, limitLowStop(), limitHighStop());
    snprintf(calNote, sizeof(calNote), "The resistance is at the very end of its travel (the sensor reads %d). Move it toward the middle first, then try again.", startPos);
    return false;
  }

  if (hadCal && tunedEnds == (TUNED_LOW | TUNED_HIGH) && recalKeep) return calibrateKeepEnds(prevMin, prevMax);
  if (travelRange > 0) return calibrateFromStart(hadCal, prevMin, prevMax);

  int endA = 0, endB = 0;

  SweepResult r1 = sweepChecked(+1, endA);
  BikeLog.printf("  Dir A: %s at %d (peak speed about %.0f counts/s)\n", resultName(r1), endA, lastSweepSpeed);
  if (r1 == SWEEP_STALLED && lastSweepSpeed > 5.0f && lastSweepSpeed < MIN_SWEEP_SPEED) {
    snprintf(calNote, sizeof(calNote), "The motor ran slowly going one way (about %.0f counts per second; it normally manages about 350) and the sweep stopped early. Check the motor power supply, the wiring, and whether the driver chip is hot, then try again.", lastSweepSpeed);
    BikeLog.println("  Aborting: the motor is too slow in direction A");
    return false;
  }
  if (r1 == SWEEP_TIMEOUT) {
    BikeLog.println("  Aborting: timeout");
    snprintf(calNote, sizeof(calNote), "The motor ran for too long without reaching an end and was stopped. Check the motor and sensor.");
    return false;
  }
  delay(400);

  SweepResult r2 = sweepChecked(-1, endB);
  BikeLog.printf("  Dir B: %s at %d (peak speed about %.0f counts/s)\n", resultName(r2), endB, lastSweepSpeed);
  if (r2 == SWEEP_STALLED && lastSweepSpeed > 5.0f && lastSweepSpeed < MIN_SWEEP_SPEED) {
    snprintf(calNote, sizeof(calNote), "The motor ran slowly going the other way (about %.0f counts per second; it normally manages about 350) and the sweep stopped early. Check the motor power supply, the wiring, and whether the driver chip is hot, then try again.", lastSweepSpeed);
    BikeLog.println("  Aborting: the motor is too slow in direction B");
    return false;
  }
  if (r2 == SWEEP_TIMEOUT) {
    BikeLog.println("  Aborting: timeout");
    snprintf(calNote, sizeof(calNote), "The motor ran for too long without reaching an end and was stopped. Check the motor and sensor.");
    return false;
  }

  // Which sweep found the low end and which the high end (direction A is expected to raise the reading)
  int lo, hi;
  SweepResult rLo, rHi;
  if (endA < endB) { lo = endA; rLo = r1; hi = endB; rHi = r2; }
  else             { lo = endB; rLo = r2; hi = endA; rHi = r1; }

  BikeLog.printf("  Rest positions: low end %d (preset hard limit %d), high end %d (preset hard limit %d)\n",
                lo, hardPotMin, hi, hardPotMax);
  if (lo < hardPotMin)
    BikeLog.printf("  WARNING: the mechanism coasted to %d, past the preset hard limit %d. "
                  "Raise the LOW-end stopping allowance in the setup page by at least %d.\n", lo, hardPotMin, hardPotMin - lo);
  if (hi > hardPotMax)
    BikeLog.printf("  WARNING: the mechanism coasted to %d, past the preset hard limit %d. "
                  "Raise the HIGH-end stopping allowance in the setup page by at least %d.\n", hi, hardPotMax, hi - hardPotMax);

  if (hi - lo < MIN_TRAVEL) {
    BikeLog.printf("  Aborting: travel too small (%d..%d). Check pot wiring / motor power, and start the "
                  "calibration from mid-range.\n", lo, hi);
    snprintf(calNote, sizeof(calNote), "The motor only moved the sensor from %d to %d. Check the sensor wiring and the motor power.", lo, hi);
    calNotePower();
    return false;
  }

  // An end found by a preset limit is already inside the safe zone. An end found by a stall gets the
  // usual safety margin.
  calMin = (rLo == SWEEP_LIMIT) ? lo : lo + END_MARGIN;
  calMax = (rHi == SWEEP_LIMIT) ? hi : hi - END_MARGIN;
  clampExtents();
  if (hadCal && (prevMax - prevMin) >= MIN_TRAVEL && (calMax - calMin) * 10 < (prevMax - prevMin) * 7) {
    snprintf(calWarn, sizeof(calWarn),
             "Note: the new range (%d to %d) is much smaller than before (%d to %d). If the bike should be able to move further, check that nothing is blocking it and recalibrate.",
             calMin, calMax, prevMin, prevMax);
    BikeLog.println(calWarn);
  }
  if (!keepTunedEnd(hadCal, prevMin, prevMax)) return false;
  potMin = calMin;                  // a new calibration resets the working limits to the full extents
  potMax = calMax;
  saveLimits();

  calibrated = true;
  BikeLog.printf("Calibration OK. Usable range: %d .. %d\n", potMin, potMax);
  return true;
}

bool loadCalibration() {
  prefs.begin("motorcal", true);
  bool have = prefs.isKey("min") && prefs.isKey("max");
  bool haveExt = prefs.isKey("cmin") && prefs.isKey("cmax");
  tunedEnds = have ? (prefs.getInt("tuned", 0) & (TUNED_LOW | TUNED_HIGH)) : 0;
  int rawMin = 0, rawMax = 0, rawCMin = 0, rawCMax = 0;
  if (have) {
    rawMin = prefs.getInt("min");
    rawMax = prefs.getInt("max");
    if (haveExt) {
      rawCMin = prefs.getInt("cmin");
      rawCMax = prefs.getInt("cmax");
    }
  }
  prefs.end();
  if (!have || (rawMax - rawMin) < MIN_LIMIT_SPAN) return false;
  if (haveExt && (rawCMax - rawCMin) >= MIN_LIMIT_SPAN) { calMin = rawCMin; calMax = rawCMax; }
  else                                                  { calMin = rawMin;  calMax = rawMax; }   // older save: its limits are the extents
  clampExtents();                   // the preset limits may have changed since these were saved
  potMin = rawMin;
  potMax = rawMax;
  clampLimits();                    // working limits stay inside the extents
  return true;
}

// ======================================================================
// Limit editing (encoder / serial)
// ======================================================================
void printLimits() {
  BikeLog.printf("Hard limits: %d..%d (stored limits stay %d counts inside at the low end and %d at the high end: %d..%d)\n",
                hardPotMin, hardPotMax, allowLow, allowHigh, softMinBound(), softMaxBound());
  BikeLog.printf("Calibrated extents: %d..%d\n", calMin, calMax);
  BikeLog.printf("Working limits:     low=%d high=%d   (setmin/setmax/edit work inside the extents; limitsreset restores them)\n",
                potMin, potMax);
}

// How far the ends may be moved: within the calibrated ends, or (fine tune) as far as the motor may ever go
int editLowest()  { return tuneMode ? limitLowStop() : calMin; }
int editHighest() { return tuneMode ? limitHighStop() : calMax; }
#if ENABLE_WEB
void tuneEnded(bool saved);
#endif

void editStart() {
  if (!calibrated) { BikeLog.println("Calibrate first (send 'c')."); return; }
  if (fault)       { BikeLog.println("Clear the fault first."); return; }
  backupMin = potMin;
  backupMax = potMax;
  editMode = EDIT_LOW;
  holding = false;
  target = (float)potMin;
  BikeLog.printf("EDIT LOW LIMIT (now %d, allowed %d..%d). Turn the encoder (%d counts/click); the motor follows.\n"
                "  Click (or 'e') = accept and edit the HIGH limit.  Double-click, hold or 'x' = cancel.\n",
                potMin, editLowest(), potMax - MIN_LIMIT_SPAN, tuneMode ? TUNE_STEP : LIMIT_STEP);
}

void editAdvance() {
#if ENABLE_WEB
  if (tuneMode) {                                // fine tune: this one end is saved, in place of the one the calibration found
    if (editMode == EDIT_LOW) { calMin = potMin; tunedEnds |= TUNED_LOW; }
    else                      { calMax = potMax; tunedEnds |= TUNED_HIGH; }
    saveLimits();
    BikeLog.printf("Fine tune: %s end saved. Range: %d .. %d\n", editMode == EDIT_LOW ? "low" : "high", potMin, potMax);
    tuneEnded(true);
    return;
  }
#endif
  if (editMode == EDIT_LOW) {
    editMode = EDIT_HIGH;
    holding = false;
    target = (float)potMax;
    BikeLog.printf("EDIT HIGH LIMIT (now %d, allowed %d..%d). Turn the encoder; the motor follows.\n"
                  "  Click (or 'e') = save both limits.  Double-click, hold or 'x' = cancel.\n",
                  potMax, potMin + MIN_LIMIT_SPAN, editHighest());
  } else if (editMode == EDIT_HIGH) {
    saveLimits();
    editMode = EDIT_NONE;
    target = constrain(target, (float)potMin, (float)potMax);
    holding = false;
    BikeLog.printf("Limits saved: %d .. %d\n", potMin, potMax);
  }
}

void editCancel() {
  if (editMode == EDIT_NONE) return;
  potMin = backupMin;
  potMax = backupMax;
  editMode = EDIT_NONE;
  target = constrain(target, (float)potMin, (float)potMax);
  holding = false;
  BikeLog.printf("Limit edit cancelled. Limits restored: %d .. %d\n", potMin, potMax);
#if ENABLE_WEB
  if (tuneMode) tuneEnded(false);
#endif
}

// Move the limit being edited (always inside the allowed bounds); the motor follows. Returns false if it cannot go further.
bool moveLimit(int delta) {
  int& limit = (editMode == EDIT_LOW) ? potMin : potMax;
  const int before = limit;
  if (editMode == EDIT_LOW)       potMin = constrain(potMin + delta, editLowest(), potMax - MIN_LIMIT_SPAN);
  else if (editMode == EDIT_HIGH) potMax = constrain(potMax + delta, potMin + MIN_LIMIT_SPAN, editHighest());
  else return false;
  target = (float)limit;
  tuneLastUse = millis();
  BikeLog.printf("  %s limit = %d\n", editMode == EDIT_LOW ? "low" : "high", limit);
  return limit != before;
}

// Encoder clicks while editing
void applyLimitClicks(int32_t clicks) {
  moveLimit((int)clicks * (tuneMode ? TUNE_STEP : LIMIT_STEP) * ENC_DIRECTION * (RESISTANCE_RISES_WITH_POT ? 1 : -1));
}

// ======================================================================
// Diagnostics
// ======================================================================

// Live pot readout with the motor off: move the mechanism by hand and watch the values
void potMonitor() {
  stopMotor();
  BikeLog.println("Pot monitor for 15 s (motor off). Move the mechanism by hand...");
  uint32_t t0 = millis();
  while (millis() - t0 < 15000) {
    BikeLog.printf("pot=%d\n", readPot());
    delay(100);
  }
  BikeLog.println("Pot monitor done.");
}

// Wiring/strength check: pulse each direction, report the pot change, peak speed and start lag
// (and, with SWEEP_DEBUG, the raw pot trace every 50 ms).
void directionTest(int testPwm) {
  stopMotor();
  int startPos = readPot();
  if (startPos < 400 || startPos > 3700) {
    BikeLog.printf("Pot is near the end of its track (%d). Move the mechanism toward mid-range first "
                  "(send 'm' if calibrated, or move it by hand), then repeat 'd'.\n", startPos);
    return;
  }
  if (controlMode == CONTROL_FULLSPEED) testPwm = 255;   // full-speed mode has no duty control
  BikeLog.printf("Direction test (PWM %d, %lu ms per pulse; ADC rail guard still applies)...\n",
                testPwm, (unsigned long)DIR_TEST_MS);
  for (int dir = 1; dir >= -1; dir -= 2) {
    const int before = readPot();
    int prev = before;
    uint32_t prevT = millis();
    uint32_t lastDbg = 0;
    float peak = 0;
    long lagMs = -1;                                     // start of the first 100 ms window with real movement
    int  win = 0;                                        // window counter (first window holds the start jump)

    BikeLog.printf("  Dir %s: start pot=%d\n", dir > 0 ? "A" : "B", before);
    drive(dir * testPwm);
    const uint32_t t0 = millis();
    while (millis() - t0 < DIR_TEST_MS) {
      uint32_t now = millis();
      int v = readPot();
      if (v <= limitLowStop() || v >= limitHighStop()) break;
      if (SWEEP_DEBUG && now - lastDbg >= 50) {
        lastDbg = now;
        BikeLog.printf("    t=%lu pot=%d\n", (unsigned long)(now - t0), v);
      }
      if (now - prevT >= 100) {                          // speed over 100 ms windows
        float sp = fabsf((v - prev) * 1000.0f / (now - prevT));
        if (sp > peak) peak = sp;
        if (win >= 1 && lagMs < 0 && sp > 150) lagMs = (long)(now - t0) - 100;   // 100 ms resolution
        win++;
        prev = v;
        prevT = now;
      }
      delay(5);
    }
    brake();
    delay(100);
    int after = readPot();
    BikeLog.printf("  Dir %s: pot %d -> %d (change %d), peak speed about %.0f counts/s, start lag ",
                  dir > 0 ? "A" : "B", before, after, after - before, peak);
    if (lagMs >= 0) BikeLog.printf("about %ld ms (100 ms resolution)\n", lagMs);
    else            BikeLog.println("none seen (did not move)");
    delay(500);
  }
  BikeLog.println("Expected: the two changes have opposite signs and are well above noise (~5 counts).");
  BikeLog.println("Same sign or ~0 = motor not moving: check supply voltage, enable (pin 1 <- GPIO22), wiring.");
}

// ======================================================================
// Control state management
// ======================================================================
void resetControlState(float newTarget) {
  lastDetent = currentDetent();            // so the encoder doesn't cause a jump

  target = constrain(newTarget, (float)potMin, (float)potMax);
  velocity = 0;
  holding = false;
  deadMoves = 0;
  winStart = millis();
  winStartPos = readPot();
  fault = false;
  controlReset();
  drive(0);
}

#if ENABLE_WEB
void tuneFault();
#endif
void setFault(const char* reason) {
  const bool tuning = tuneMode;
  if (editMode != EDIT_NONE) editCancel();
#if ENABLE_WEB
  if (tuning) tuneFault();
#endif
  fault = true;
  brake();
  controlReset();
  BikeLog.printf("FAULT: %s. Send 'm' or %s to clear it.\n", reason, CLEAR_FAULT_HINT);
}

void doCalibrationAndSettle() {
  if (editMode != EDIT_NONE) editCancel();
  if (calibrate()) {
    resetLag();                                    // a fresh calibration: start learning the start-up lag afresh
    resetControlState((potMin + potMax) / 2.0f);   // then the controller moves to mid-range
  } else {
    BikeLog.println("Calibration failed. Motor disabled until a successful calibration.");
    calibrated = loadCalibration();                // fall back to old values if any
    if (calibrated) resetControlState(readPot());
  }
}

// ======================================================================
// Positioning controller. Called every LOOP_MS with the latest reading.
//   err    = target - position
//   inHold = settled inside the (hysteresis) deadband: no movement wanted
// ======================================================================
void startBrake(uint32_t now) {
  motorBrakeOn();
  state = ST_BRAKE;
  stateSince = now;
}

void controlStepFull(uint32_t now, int posI, float err, bool inHold, float dt) {
  (void)dt;

  if (state == ST_RUN || state == ST_PULSE) {
    // Hard limit guard: never continue driving outward past the calibrated limits
    if ((moveDir > 0 && posI >= potMax + HARD_MARGIN) ||
        (moveDir < 0 && posI <= potMin - HARD_MARGIN)) {
      startBrake(now);
      return;
    }
    // Arrived (ignore the first START_BLANK_MS: the reading jumps when the motor starts)
    if ((now - stateSince) > START_BLANK_MS && fabsf(err) <= DEADBAND) {
      startBrake(now);
      return;
    }
  }

  switch (state) {

    case ST_IDLE:
      if (!inHold) {
        moveDir = (err > 0) ? 1 : -1;

        // Do not start a move outward past a limit
        if ((moveDir > 0 && posI >= potMax + HARD_MARGIN) ||
            (moveDir < 0 && posI <= potMin - HARD_MARGIN)) break;

        moveStartPos = posI;
        moveStartErr = fabsf(err);
        moveWasPulse = (fabsf(err) <= PULSE_ZONE);
        stateSince = now;
        drive(moveDir * 255);

        if (fabsf(err) > PULSE_ZONE) {
          state = ST_RUN;
          runWinStart = now;
          runWinPos = posI;
        } else {
          // Timed pulse: start-up lag (per direction) + run time for the distance, minus what the
          // acceleration and braking cover on their own.
          uint32_t lag = (moveDir > 0) ? lagUp : lagDown;
          float extra = (fabsf(err) - PULSE_FREE_COUNTS) * PULSE_MS_PER_COUNT;
          if (extra < (float)PULSE_MIN_EXTRA_MS) extra = (float)PULSE_MIN_EXTRA_MS;
          pulseMs = lag + (uint32_t)extra;
          if (pulseMs > PULSE_MAX_MS) pulseMs = PULSE_MAX_MS;
          state = ST_PULSE;
        }
      }
      break;

    case ST_RUN: {
      // Brake at the computed point: speed * BRAKE_TAU is how far the brake needs to stop us.
      // (Ignored for the first START_BLANK_MS: start-up lag and the reading jump make speed meaningless.)
      if ((now - stateSince) > START_BLANK_MS) {
        if (fabsf(velocity) > COAST_SPEED && (err * velocity) > 0 &&
            fabsf(err) <= fabsf(velocity) * (err > 0 ? BRAKE_TAU_UP : BRAKE_TAU_DOWN) + BRAKE_MARGIN) {
          startBrake(now);
          break;
        }
      }
      // Faults: not moving, or moving the wrong way
      if (now - runWinStart >= STALL_FAULT_MS) {
        if (abs(posI - runWinPos) < STALL_MIN_MOVE) {
          setFault("motor running but pot not moving (stall / wiring / end stop)");
          break;
        }
        runWinStart = now;
        runWinPos = posI;
      }
      if ((now - stateSince) > WRONG_WAY_BLANK_MS &&
          ((posI - moveStartPos) * moveDir) < -WRONG_WAY_COUNTS) {
        setFault("motor moving the wrong way - run the setup wizard again");
      }
      break;
    }

    case ST_PULSE:
      if (now - stateSince >= pulseMs) startBrake(now);
      break;

    case ST_BRAKE:
      if (now - stateSince >= BRAKE_HOLD_MS) {
        if (!HOLD_BRAKE) drive(0);               // release (coast)
        else { motorOffAtUs = micros(); motorOn = false; }   // brake held: nothing is switching, so the speed sensor is trusted again
        state = ST_SETTLE;
        stateSince = now;
      }
      break;

    case ST_SETTLE:
      if (now - stateSince >= SETTLE_MS) {
        // Self-tune the start-up lag of timed pulses from how the pulse went
        int progress = (posI - moveStartPos) * moveDir;      // movement in the intended direction
        if (moveWasPulse && moveStartPos >= potMin && moveStartPos <= potMax) {   // not while recovering from outside the working range
          uint32_t &lag = (moveDir > 0) ? lagUp : lagDown;
          if (progress < WEAK_PULSE_COUNTS && fabsf(target - (float)posI) > DEADBAND) {
            lag += LAG_STEP_MS;
            if (lag > LAG_MAX_MS) lag = LAG_MAX_MS;
            BikeLog.printf("  (pulse %s was too weak: start-up lag estimate now %lu ms)\n",
                          moveDir > 0 ? "up" : "down", (unsigned long)lag);
            lagDirty = true;
            lagDirtyAt = now;
          } else if (progress > moveStartErr + DEADBAND) {
            lag = (lag > LAG_MIN_MS + LAG_SHRINK_MS) ? (lag - LAG_SHRINK_MS) : LAG_MIN_MS;
            BikeLog.printf("  (pulse %s overshot: start-up lag estimate now %lu ms)\n",
                          moveDir > 0 ? "up" : "down", (unsigned long)lag);
            lagDirty = true;
            lagDirtyAt = now;
          }
        }

        // Did that move actually do anything?
        if (abs(posI - moveStartPos) < 2) {
          if (++deadMoves >= MAX_DEAD_MOVES) {
            setFault("motor not responding to moves - raise LAG_UP_MS/LAG_DOWN_MS or check supply/wiring");
            break;
          }
        } else {
          deadMoves = 0;
        }
        state = ST_IDLE;
      }
      break;
  }
}

void controlStepPwm(uint32_t now, int posI, float err, bool inHold, float dt) {

  if (inHold) {
    drive(0);
    wasDriving = false;
    lastIntended = 0;
    coastLatch = false;
    integral = 0;
    winStart = now;
    winStartPos = posI;
    return;
  }

  // PID with anti-windup, derivative on measurement
  if (fabsf(err) < I_ZONE) {
    integral += err * Ki * dt;
    integral = constrain(integral, -I_LIMIT, I_LIMIT);
  } else {
    integral = 0;
  }

  // Ignore the speed estimate just after the motor starts (the reading jumps then)
  float vUse = ((now - driveStartAt) < START_BLANK_MS) ? 0.0f : velocity;

  float out = Kp * err + integral - Kd * vUse;

  // Time to slow down? Either the speed (D) term has overpowered the P term, or the remaining
  // distance is within what the brake needs to stop us at the current speed.
  bool wantCoast = (COAST_ON_D_TERM && out * err <= 0) ||
                   (fabsf(vUse) > COAST_SPEED && (err * vUse) > 0 &&
                    fabsf(err) <= fabsf(vUse) * (err > 0 ? BRAKE_TAU_UP : BRAKE_TAU_DOWN) + BRAKE_MARGIN);

  // Coast LATCH: once we cut the drive to coast in, STAY off until the motor has actually slowed
  // down. Without this the drive flips on and off as the speed estimate crosses the threshold, and
  // every re-start costs a breakaway (up to ~0.6 s going down).
  if (wantCoast && !coastLatch) {
    coastLatch = true;
    if (BRAKE_ON_COAST && fabsf(vUse) > COAST_SPEED) brake();   // short active brake, then release
    coastSince = millis();
  }
  if (coastLatch) {
    uint32_t coastFor = now - coastSince;
    if ((fabsf(velocity) < STOP_SPEED && coastFor > COAST_MIN_MS) || coastFor > COAST_MAX_MS) {
      coastLatch = false;                         // motor has slowed/stopped: normal drive may resume
    }
  }

  if (coastLatch) {
    out = 0;
  } else {
    float minPwm = (out > 0) ? MIN_PWM_UP : MIN_PWM_DOWN;                // friction floor per direction
    if (!COAST_ON_D_TERM && out * err <= 0)                               // D term outweighs P, but not yet time to brake:
      out = (err > 0) ? (float)(MIN_PWM_UP) : -(float)(MIN_PWM_DOWN);     //   keep going at the lowest drive
    if (out * err <= 0) out = 0;                                          // never reverse against err
    else {
      if (fabsf(out) < minPwm) out = (out >= 0) ? minPwm : -minPwm;
      out = constrain(out, -(float)MAX_PWM, (float)MAX_PWM);
    }
  }

  int pwm = (int)(out);

  // Hard limit guard: never push outward past the calibrated limits. That ends the move: once the motor is off the reading comes
  // back a little, and without "holding" the motor would be started again at once, over and over.
  if (out > 0 && posI >= potMax + HARD_MARGIN) { stopMotor(); pwm = 0; holding = true; }
  if (out < 0 && posI <= potMin - HARD_MARGIN) { stopMotor(); pwm = 0; holding = true; }

  drive(pwm);
  if (pwm != 0 && !wasDriving) driveStartAt = now;
  wasDriving = (pwm != 0);

  // Fault detection
  int intended = (out > 0) ? 1 : (out < 0 ? -1 : 0);
  if (intended != 0 && intended != lastIntended) {   // drive direction changed: restart the windows
    winStart = now;
    winStartPos = posI;
  }
  if (intended != 0) lastIntended = intended;

  if (now - winStart >= STALL_FAULT_MS) {
    if (abs(posI - winStartPos) < STALL_MIN_MOVE && pwm != 0) {
      setFault("motor driven but pot not moving (stall / wiring / end stop)");
    }
    winStart = now;
    winStartPos = posI;
  }
  // Wrong way: pot moves against the drive. Judged only after a short blank so start-up lag and the
  // reading jump are not misread.
  if (!fault && pwm != 0 && (now - winStart) > WRONG_WAY_BLANK_MS &&
      ((posI - winStartPos) * intended) < -WRONG_WAY_COUNTS) {
    setFault("motor moving the wrong way - run the setup wizard again");
  }
}

// The learned correction for a move that still has 'err' to go. Until it is learned, a short move is not changed by more than half
// its length. After that it gets the full correction: the reading is off by the same amount however short the move is.
bool stopsLearned(bool up) { return stopLearned[up ? 1 : 0] >= STOP_FAST_MOVES; }

void pwmPickCorr(float err) {
  float most = stopsLearned(err > 0) ? STOP_CORR_MAX : fabsf(err) / 2;
  moveCorr = constrain(stopCorr[err > 0 ? 1 : 0], -most, most);
}

// A new target, perhaps in the middle of a move
void pwmNewTarget(float pos, float err) {
  if (stopSettings != motorFingerprint()) {
    forgetStops();
    BikeLog.println("The motor settings have changed: the stop corrections are learned again.");
  }
  extraMoves = 0;
  if (!wasDriving && !coastLatch) moveOpen = false;                // at rest: the last move no longer has a target to be judged by
  if (!moveOpen) holdErrAvg = 0;
  if (err * pwmMoveDir < 0) moveFromPos = pos;                     // turning round
  pwmPickCorr(err);
}

// The error to steer by. At rest the reading is true. While the motor is powered, aim beside the target by the learned amount.
float pwmSteerError(float pos, float err) {
  if (!wasDriving) {
    if (!coastLatch && !moveOpen) pwmPickCorr(err);                // the next move, if any, starts from here
    return err;
  }
  return constrain(target - moveCorr, (float)(potMin - 2 * HARD_MARGIN), (float)(potMax + 2 * HARD_MARGIN)) - pos;
}

// Called every pass after the motor was driven: when a move has come to rest, learn from where it ended.
void pwmJudgeMove(uint32_t now, float pos, float err) {
  if (wasDriving) { moveOpen = true; moveCutAt = 0; pwmMoveDir = lastIntended; return; }
  if (!moveOpen) { moveFromPos = pos; return; }
  if (coastLatch) return;
  if (moveCutAt == 0) { moveCutAt = now; moveStillAt = 0; }
  if (now - moveCutAt < STOP_CHECK_MS) return;
  if (fabsf(velocity) >= STOP_SPEED) moveStillAt = 0;
  else if (moveStillAt == 0) moveStillAt = now;
  if ((moveStillAt == 0 || now - moveStillAt < STOP_STILL_MS) && now - moveCutAt < STOP_CHECK_MAX_MS) return;
  moveOpen = false;
  const int way = pwmMoveDir > 0 ? 1 : 0;
  float &corr = stopCorr[way];
  bool nearEnd = target - moveCorr < potMin || target - moveCorr > potMax;      // the aim may have been cut short by the limits
  if (!nearEnd && (pos - moveFromPos) * pwmMoveDir >= STOP_LEARN_MOVE) {
    const bool sameMiss = err * stopLastErr[way] > 0 && fabsf(err) > STOP_SAME_MISS && fabsf(stopLastErr[way]) > STOP_SAME_MISS;
    const float rate = (stopLearned[way] < STOP_FAST_MOVES || sameMiss) ? STOP_LEARN_FAST : STOP_LEARN_SLOW;
    stopLastErr[way] = err;
    if (stopLearned[way] < STOP_FAST_MOVES) stopLearned[way]++;
    stopDirty = true;
    stopDirtyAt = now;
    corr = constrain(moveCorr - err * rate, -STOP_CORR_MAX, STOP_CORR_MAX);
    BikeLog.printf("Move %s ended %+.0f from the target (stop correction now %+.0f).\n", pwmMoveDir > 0 ? "up" : "down", -err, corr);
  }
  if (fabsf(pos - moveFromPos) >= STOP_NO_MOVE) minRunMs = STOP_MIN_RUN_MS;
  else if (fabsf(err) > DEADBAND) minRunMs = min(minRunMs + STOP_MIN_RUN_MS, START_BLANK_MS);
  if (fabsf(err) > DEADBAND && extraMoves < STOP_EXTRA_MOVES) { extraMoves++; holding = false; }
  moveFromPos = pos;
}

void controlStep(uint32_t now, int posI, float err, bool inHold, float dt) {
  if (controlMode == CONTROL_FULLSPEED) controlStepFull(now, posI, err, inHold, dt);
  else                                  controlStepPwm(now, posI, err, inHold, dt);
}

// ======================================================================
// Wheel speed and resistance level helpers
// ======================================================================

// Recompute the speed from the interrupt's data. Call often (every loop).
void updateSpeed() {
  uint32_t last, interval, count;
  bool have;
  portENTER_CRITICAL(&speedMux);
  last     = lastPulseUs;
  interval = intervalUs;
  count    = pulseCount;
  have     = haveInterval;
  portEXIT_CRITICAL(&speedMux);

  uint32_t sinceLastUs = micros() - last;

  // Tell the owner when the motor's noise was kept out of the speed (once the motor is quiet again)
  static uint32_t noiseReported = 0;
  if (!motorOn && (uint32_t)(micros() - motorOffAtUs) > MOTOR_NOISE_HOLDOFF_US && noiseRejected != noiseReported) {
    BikeLog.printf("Speed sensor: ignored %lu pulse(s) that arrived while the motor was moving (electrical noise).\n",
                  (unsigned long)(noiseRejected - noiseReported));
    noiseReported = noiseRejected;
  }

  // A new pulse arrived: update the smoothed speed from the interval just completed
  if (count != lastCountSeen) {
    lastCountSeen = count;
    if (have && interval > 0) {
      float rawMs = DIST_PER_PULSE_M / (interval * 1e-6f);
      if (rawMs <= MAX_PLAUSIBLE_MS) {
        filteredMs = (filteredMs <= 0.0f) ? rawMs : filteredMs + SPEED_SMOOTHING * (rawMs - filteredMs);
      }
    } else {
      filteredMs = 0.0f;                 // first pulse after a stop: no speed yet
    }
  }

  // While no new pulse arrives the speed cannot exceed one pulse per elapsed time, so the reading falls
  // smoothly as the wheel slows, and drops to 0 after the timeout.
  if (count > 0 && sinceLastUs < STOP_TIMEOUT_MS * 1000UL) {
    float ceilingMs = DIST_PER_PULSE_M / (sinceLastUs * 1e-6f + 1e-6f);
    float v = (filteredMs < ceilingMs) ? filteredMs : ceilingMs;
    if (have && interval > 0) {
      float overdue = (float)sinceLastUs / (float)interval;      // 1.0 = the next pulse is due now
      if (overdue > OVERDUE_ZERO) v = 0.0f;
      else if (overdue > OVERDUE_START) { float k = OVERDUE_START / overdue; v *= k * k; }
    }
    speedMs = (v * 3.6f < 0.4f) ? 0.0f : v;                      // under 0.4 km/h: call it stopped
  } else {
    filteredMs = 0.0f;
    speedMs = 0.0f;
  }
  curCount = count;
}

float tripMeters() { return (float)(curCount - tripBasePulses) * DIST_PER_PULSE_M; }

// Resistance level (0..100 % of the working range) <-> pot reading
float levelToPot(float level) {
  float f = constrain(level, 0.0f, 100.0f) / 100.0f;
  if (!RESISTANCE_RISES_WITH_POT) f = 1.0f - f;
  return (float)potMin + f * (float)(potMax - potMin);
}

float potToLevel(float pot) {
  if (potMax <= potMin) return 0.0f;
  float f = constrain((pot - (float)potMin) / (float)(potMax - potMin), 0.0f, 1.0f);
  if (!RESISTANCE_RISES_WITH_POT) f = 1.0f - f;
  return f * 100.0f;
}

#if ENABLE_BLE_FTMS
// ======================================================================
// Bluetooth LE: Fitness Machine Service (FTMS), indoor bike
//
// What apps see:
//   Indoor Bike Data (notify, once a second): speed, cadence, total distance, elapsed time
//   Fitness Machine Control Point (write): request control, reset, start/stop,
//        set target resistance level, set indoor bike simulation parameters (road grade -> resistance)
//   Supported Resistance Level Range, Fitness Machine Feature, Fitness Machine Status, Training Status
// Control Point writes arrive on the Bluetooth task, so they are queued and acted on from loop().
// ======================================================================
const uint8_t FTMS_OP_REQUEST_CONTROL = 0x00;
const uint8_t FTMS_OP_RESET           = 0x01;
const uint8_t FTMS_OP_SET_INCLINATION = 0x03;
const uint8_t FTMS_OP_SET_RESISTANCE  = 0x04;
const uint8_t FTMS_OP_START           = 0x07;
const uint8_t FTMS_OP_STOP            = 0x08;
const uint8_t FTMS_OP_SET_SIM         = 0x11;
const uint8_t FTMS_OP_RESPONSE        = 0x80;
const uint8_t FTMS_RES_SUCCESS        = 0x01;
const uint8_t FTMS_RES_NOT_SUPPORTED  = 0x02;
const uint8_t FTMS_RES_INVALID_PARAM  = 0x03;
const uint8_t FTMS_RES_FAILED         = 0x04;
const uint8_t FTMS_RES_NOT_PERMITTED  = 0x05;

BLEServer*         bleServer = nullptr;
BLECharacteristic* chBikeData = nullptr;
BLECharacteristic* chControl = nullptr;
BLECharacteristic* chStatus = nullptr;
BLECharacteristic* chTraining = nullptr;
volatile bool bleConnected = false;
volatile bool bleNeedAdvertise = false;
bool     bleWasConnected = false;
bool     ftmsControlGranted = false;     // the app has sent Request Control
bool     ftmsStarted = false;              // between Start/Resume and Stop/Pause
uint32_t ftmsElapsedMs = 0;                // workout time already accumulated
uint32_t ftmsRunSince = 0;                 // when the current run started
uint32_t lastBleNotify = 0;
uint8_t  lastBikeData[24];                 // the last Indoor Bike Data packet sent (for the 'ble' command)
int      lastBikeDataLen = 0;
uint32_t bikeDataCount = 0;                // packets sent since start-up
int      ftmsLastOp = -1;                  // the last request an app sent, and how it was answered
uint8_t  ftmsLastResult = 0;
uint32_t ftmsLastAtMs = 0;
// While an app sends the road grade, a turn of the knob is kept as a difference to the app's resistance.
bool     gradeActive = false;              // the connected app has sent a grade
float    gradeLevelPct = 0;                // resistance for the last grade (% of the working range), with gradeAdjust but without the knob
float    knobOffsetPct = 0;                // what the knob adds to it (can be negative)
bool     knobOffsetNews = false;           // it changed since the last grade: write it in the log

FtmsWrite ftmsQueue[4];
volatile uint8_t ftmsQHead = 0, ftmsQTail = 0;
portMUX_TYPE ftmsMux = portMUX_INITIALIZER_UNLOCKED;

// Road grade (%) -> resistance level (% of the working range)
float gradeToLevelPct(float g) {
  g = constrain(g, FTMS_GRADE_MIN_PCT, FTMS_GRADE_MAX_PCT);
  if (g < 0.0f) return FTMS_GRADE_FLAT_LEVEL_PCT * (g - FTMS_GRADE_MIN_PCT) / (0.0f - FTMS_GRADE_MIN_PCT);
  return FTMS_GRADE_FLAT_LEVEL_PCT + (100.0f - FTMS_GRADE_FLAT_LEVEL_PCT) * g / FTMS_GRADE_MAX_PCT;
}

// Set the resistance as a percentage of the working range. Returns 0 on success,
// 1 = not calibrated, 2 = fault active, 3 = limit edit in progress.
int setResistancePct(float pct) {
  if (!calibrated)           return 1;
  if (fault)                 return 2;
  if (editMode != EDIT_NONE) return 3;
  pct = constrain(pct, 0.0f, 100.0f);
  target = constrain(levelToPot(pct), (float)potMin, (float)potMax);
  holding = false;
  return 0;
}

// The app no longer sets the resistance by grade: the knob difference no longer means anything
void gradeEnd() {
  gradeActive = false;
  knobOffsetPct = 0;
  knobOffsetNews = false;
}

// The knob has just moved the target. During a grade ride, keep that as a difference to the app's resistance.
void gradeKnobTurned() {
  if (!gradeActive || !bleConnected || !knobOnGrade) { knobOffsetPct = 0; return; }
  knobOffsetPct = potToLevel(target) - gradeLevelPct;
  if (fabsf(knobOffsetPct) < 1.0f) knobOffsetPct = 0;              // turned back
  knobOffsetNews = true;
}

// A road grade from the app. Apps send one every second: only move the motor when the resistance really changes.
void gradeApply(const char* what, float gradePct) {
  gradeActive = true;
  gradeLevelPct = gradeToLevelPct(gradePct) + (knobOnGrade ? gradeAdjust : 0);      // app decides: exactly its hills
  if (!knobOnGrade) { knobOffsetPct = 0; knobOffsetNews = false; }
  if (knobOffsetNews) BikeLog.printf("Knob: %+.0f%% on top of the app's grade from now on\n", knobOffsetPct);
  knobOffsetNews = false;
  float pct = constrain(gradeLevelPct + knobOffsetPct, 0.0f, 100.0f);
  if (fabsf(pct - potToLevel(target)) < FTMS_SIM_MIN_CHANGE_PCT) return;
  setResistancePct(pct);
  if (knobOffsetPct != 0) BikeLog.printf("BLE: %s %.1f%% and knob %+.0f%% -> resistance %.0f%% (target %.0f)\n", what, gradePct, knobOffsetPct, pct, target);
  else                    BikeLog.printf("BLE: %s %.1f%% -> resistance %.0f%% (target %.0f)\n", what, gradePct, pct, target);
}

// "Make this my normal": move the knob difference into the saved adjustment. The resistance stays as it is.
// Returns false if there is no difference to save.
bool gradeMakeNormal() {
  if (!gradeActive || !knobOnGrade) return false;
  int now = constrain((int)lroundf(gradeAdjust + knobOffsetPct), GRADE_ADJUST_MIN, GRADE_ADJUST_MAX);
  int moved = now - gradeAdjust;
  if (moved == 0) return false;
  gradeAdjust = now;
  gradeLevelPct += moved;
  knobOffsetPct -= moved;
  if (fabsf(knobOffsetPct) < 1.0f) knobOffsetPct = 0;              // only rounding is left
  knobOffsetNews = false;
  return true;
}

// ---- Control Point write queue (BLE task -> loop) ----
#if BLE_USE_NIMBLE
// Does every message arrive, and does every reply reach the app? Filled in the Bluetooth task, printed by bleChecks().
volatile uint32_t bleWrites = 0, bleReplyOk = 0, bleReplyBad = 0, bleQueueFull = 0;
volatile int bleBadCode = 0, bleSubControl = -1, bleSubData = -1;
#endif
void ftmsPush(const uint8_t* d, size_t n) {
  if (n == 0 || n > 20) return;
  portENTER_CRITICAL(&ftmsMux);
  uint8_t next = (ftmsQHead + 1) % 4;
  if (next != ftmsQTail) {
    ftmsQueue[ftmsQHead].len = (uint8_t)n;
    memcpy(ftmsQueue[ftmsQHead].data, d, n);
    ftmsQHead = next;
  }
#if BLE_USE_NIMBLE
  else bleQueueFull = bleQueueFull + 1;
#endif
  portEXIT_CRITICAL(&ftmsMux);
}

bool ftmsPop(FtmsWrite &out) {
  bool got = false;
  portENTER_CRITICAL(&ftmsMux);
  if (ftmsQTail != ftmsQHead) {
    out = ftmsQueue[ftmsQTail];
    ftmsQTail = (ftmsQTail + 1) % 4;
    got = true;
  }
  portEXIT_CRITICAL(&ftmsMux);
  return got;
}

class FtmsServerCallbacks : public BLEServerCallbacks {
#if BLE_USE_NIMBLE
  void onConnect(BLEServer *server, BLEConnInfo& info) override { bleConnected = true; }
  void onDisconnect(BLEServer *server, BLEConnInfo& info, int reason) override { bleConnected = false; bleNeedAdvertise = true; }
#else
  void onConnect(BLEServer *server) { bleConnected = true; }
  void onDisconnect(BLEServer *server) { bleConnected = false; bleNeedAdvertise = true; }
#endif
};

#if BLE_USE_NIMBLE
class BikeDataCallbacks : public BLECharacteristicCallbacks {
  void onSubscribe(BLECharacteristic *c, BLEConnInfo& info, uint16_t sub) override { bleSubData = sub; }
};
#endif

class FtmsControlCallbacks : public BLECharacteristicCallbacks {
#if BLE_USE_NIMBLE
  void onSubscribe(BLECharacteristic *c, BLEConnInfo& info, uint16_t sub) override { bleSubControl = sub; }
  void onStatus(BLECharacteristic *c, BLEConnInfo& info, int code) override {
    if (code == 0 || code == BLE_HS_EDONE) bleReplyOk = bleReplyOk + 1;          // the app confirmed it
    else { bleReplyBad = bleReplyBad + 1; bleBadCode = code; }
  }
  void onWrite(BLECharacteristic *c, BLEConnInfo& info) override { bleWrites = bleWrites + 1; NimBLEAttValue v = c->getValue(); ftmsPush(v.data(), v.length()); }
#else
  void onWrite(BLECharacteristic *c) { ftmsPush(c->getData(), c->getLength()); }
#endif
};

const char* ftmsResultName(uint8_t result) {
  switch (result) {
    case FTMS_RES_SUCCESS:       return "success";
    case FTMS_RES_NOT_SUPPORTED: return "not supported";
    case FTMS_RES_INVALID_PARAM: return "invalid parameter";
    case FTMS_RES_FAILED:        return "operation failed (not calibrated, a fault, or editing limits)";
    case FTMS_RES_NOT_PERMITTED: return "control not permitted (the app must send Request Control, 00, first)";
    default:                     return "?";
  }
}

// Answer a Control Point request: an INDICATION "80 <request> <result>". The app only receives it if it has
// subscribed to indications on the Control Point (not just notifications). Every request is also printed here.
void ftmsRespond(uint8_t op, uint8_t result) {
  ftmsLastOp = op;
  ftmsLastResult = result;
  ftmsLastAtMs = millis();
  BikeLog.printf("BLE: app request %02X answered with %s\n", op, ftmsResultName(result));
  uint8_t r[3] = { FTMS_OP_RESPONSE, op, result };
#if BLE_USE_NIMBLE
  // From its own buffer: the characteristic's value is also where the app's next message lands, which could overwrite the reply
  if (!chControl->indicate(r, 3)) BikeLog.println("BLE check: this reply could NOT be sent.");
#else
  chControl->setValue(r, 3);
  chControl->indicate();
#endif
}

void ftmsStatus(const uint8_t *d, size_t n) {
  chStatus->setValue((uint8_t *)d, n);
  chStatus->notify();
}

// Training Status: idle until the app starts a workout, then "manual mode (quick start)"
void ftmsNotifyTraining() {
  uint8_t t[2] = { 0x00, (uint8_t)(ftmsStarted ? 0x0D : 0x01) };   // flags; status 0x0D manual mode, 0x01 idle
  chTraining->setValue(t, 2);
  chTraining->notify();
}

// Start or pause the workout clock
void ftmsSetRunning(bool run) {
  uint32_t now = millis();
  if (run && !ftmsStarted)       { ftmsStarted = true;  ftmsRunSince = now; }
  else if (!run && ftmsStarted)  { ftmsElapsedMs += now - ftmsRunSince; ftmsStarted = false; }
  ftmsNotifyTraining();
}

uint16_t ftmsElapsedSeconds() {
  uint32_t ms = ftmsElapsedMs + (ftmsStarted ? (millis() - ftmsRunSince) : 0);
  uint32_t sec = ms / 1000;
  return (uint16_t)(sec > 65535 ? 65535 : sec);
}

// Act on one Control Point request (called from loop())
void ftmsHandleWrite(const FtmsWrite &w) {
  uint8_t op = w.data[0];

  // An app that reconnects during a ride may go on sending the hills without asking for control again (seen with QZ).
  // Refusing them left the rider with a fixed resistance, so a resistance or grade counts as the request.
  if (!ftmsControlGranted && (op == FTMS_OP_SET_RESISTANCE || op == FTMS_OP_SET_INCLINATION || op == FTMS_OP_SET_SIM)) {
    ftmsControlGranted = true;
    BikeLog.println("BLE: app took control (without asking for it first).");
  }

  if (op != FTMS_OP_REQUEST_CONTROL && !ftmsControlGranted) {
    ftmsRespond(op, FTMS_RES_NOT_PERMITTED);
    return;
  }

  switch (op) {
    case FTMS_OP_REQUEST_CONTROL:
      ftmsControlGranted = true;
      ftmsRespond(op, FTMS_RES_SUCCESS);
      BikeLog.println("BLE: app took control.");
      break;

    case FTMS_OP_RESET: {
      gradeEnd();
      tripBasePulses = curCount;                 // new session: distance and time start again
      ftmsSetRunning(false);                     // stop the clock first (this adds the current run to the total)...
      ftmsElapsedMs = 0;                         // ...then clear the total
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[1] = { 0x01 };
      ftmsStatus(st, 1);
      break;
    }

    case FTMS_OP_SET_RESISTANCE: {
      if (w.len < 2) { ftmsRespond(op, FTMS_RES_INVALID_PARAM); break; }
      uint8_t lvl = w.data[1];                   // 0.1 level units
      if (lvl > resSetMax) { ftmsRespond(op, FTMS_RES_INVALID_PARAM); break; }
      float pct = lvl * 100.0f / (float)resSetMax;
      if (setResistancePct(pct) != 0) { ftmsRespond(op, FTMS_RES_FAILED); break; }
      gradeEnd();
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[2] = { 0x07, lvl };
      ftmsStatus(st, 2);
      BikeLog.printf("BLE: resistance level %.1f -> %.0f%% (target %.0f)\n", lvl / 10.0f, pct, target);
      break;
    }

    case FTMS_OP_START: {
      ftmsSetRunning(true);
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[1] = { 0x04 };
      ftmsStatus(st, 1);
      break;
    }

    case FTMS_OP_STOP: {
      if (w.len < 2) { ftmsRespond(op, FTMS_RES_INVALID_PARAM); break; }
      ftmsSetRunning(false);
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[2] = { 0x02, w.data[1] };       // 1 = stop, 2 = pause
      ftmsStatus(st, 2);
      break;
    }

    case FTMS_OP_SET_INCLINATION: {                  // inclination in 0.1 %: treated like a road grade
      if (!FTMS_ACCEPT_SIM_PARAMS) { ftmsRespond(op, FTMS_RES_NOT_SUPPORTED); break; }
      if (w.len < 3) { ftmsRespond(op, FTMS_RES_INVALID_PARAM); break; }
      if (!calibrated || fault || editMode != EDIT_NONE) { ftmsRespond(op, FTMS_RES_FAILED); break; }
      int16_t incl = (int16_t)(w.data[1] | (w.data[2] << 8));
      gradeApply("inclination", incl * 0.1f);
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[3] = { 0x06, w.data[1], w.data[2] };   // Fitness Machine Status: target inclination changed
      ftmsStatus(st, 3);
      break;
    }

    case FTMS_OP_SET_SIM: {
      if (!FTMS_ACCEPT_SIM_PARAMS) { ftmsRespond(op, FTMS_RES_NOT_SUPPORTED); break; }
      if (w.len < 7) { ftmsRespond(op, FTMS_RES_INVALID_PARAM); break; }
      if (!calibrated || fault || editMode != EDIT_NONE) { ftmsRespond(op, FTMS_RES_FAILED); break; }
      int16_t grade = (int16_t)(w.data[3] | (w.data[4] << 8));     // 0.01 %
      gradeApply("grade", grade * 0.01f);
      ftmsRespond(op, FTMS_RES_SUCCESS);
      uint8_t st[7] = { 0x12, w.data[1], w.data[2], w.data[3], w.data[4], w.data[5], w.data[6] };
      ftmsStatus(st, 7);                         // tell the app the simulation parameters were accepted
      break;
    }

    default:
      ftmsRespond(op, FTMS_RES_NOT_SUPPORTED);
      break;
  }
}

// Power estimate (watts) from pedalling speed and the resistance setting. The bike cannot measure power.
// The table holds power-meter readings taken on an Echelon bike: one row for every 10 rpm from 60 to 120, one column
// for each Echelon resistance level from 5 to 32. The position sensor's 0..100% is taken as levels 1..32, evenly spaced.
// (The last few values of the 110 and 120 rpm rows were not measured: they are extrapolated.)
const int16_t POWER_TABLE[7][28] = {
  {  21,  22,  24,  26,  28,  29,  31,  35,  37,  43,  47,  55,  62,  68,  75,  89,  99, 116, 127, 147, 169, 210, 231, 260, 287, 316, 353, 380 },
  {  27,  28,  30,  33,  34,  36,  39,  44,  47,  52,  60,  68,  77,  85,  98, 121, 125, 148, 168, 189, 218, 266, 287, 342, 366, 398, 456, 488 },
  {  32,  34,  37,  38,  43,  44,  47,  52,  58,  61,  73,  82,  93, 104, 125, 141, 154, 183, 206, 229, 269, 311, 362, 402, 432, 494, 555, 602 },
  {  37,  39,  43,  46,  48,  52,  56,  63,  68,  74,  89,  97, 109, 123, 152, 168, 184, 226, 245, 271, 319, 385, 413, 473, 513, 568, 651, 711 },
  {  41,  45,  50,  51,  56,  62,  65,  73,  78,  87, 102, 113, 128, 144, 170, 194, 228, 254, 277, 337, 374, 436, 487, 552, 589, 664, 731, 804 },
  {  47,  52,  54,  59,  65,  67,  79,  80,  90,  98, 113, 130, 144, 161, 193, 218, 253, 289, 333, 376, 421, 491, 574, 624, 661, 765, 833, 916 },
  {  54,  57,  61,  64,  71,  78,  86,  93, 101, 110, 128, 145, 165, 188, 209, 245, 283, 320, 375, 415, 474, 541, 628, 677, 730, 824, 907, 998 }
};

// One row of the table at a level between 1 and 32 (levels 1..4 continue the slope of levels 5..8)
float powerAtLevel(int row, float level) {
  const int16_t* w = POWER_TABLE[row];
  if (level < 5.0f) {
    float atOne = (float)w[0] - 4.0f * (float)(w[3] - w[0]) / 3.0f;
    return atOne + (level - 1.0f) / 4.0f * ((float)w[0] - atOne);
  }
  float x = level - 5.0f;
  int i = constrain((int)x, 0, 26);
  return (float)w[i] + (x - (float)i) * (float)(w[i + 1] - w[i]);
}

float powerFromTable(float cadenceRpm, float levelPct) {
  float level = 1.0f + 31.0f * constrain(levelPct, 0.0f, 100.0f) / 100.0f;
  if (cadenceRpm < 60.0f) return powerAtLevel(0, level) * cadenceRpm / 60.0f;     // scaled down toward zero
  float r = (min(cadenceRpm, 150.0f) - 60.0f) / 10.0f;
  int i = constrain((int)r, 0, 5);                                                // above 120 rpm: the last step continues
  float lo = powerAtLevel(i, level), hi = powerAtLevel(i + 1, level);
  return lo + (r - (float)i) * (hi - lo);
}

int estimatePowerW(float cadenceRpm, float levelPct) {
  if (cadenceRpm < 5.0f) return 0;                                   // not pedalling
  float w = pwrTable ? powerFromTable(cadenceRpm, levelPct)
                     : cadenceRpm * ((float)pwrA / 100.0f + levelPct * (float)pwrB / 1000.0f);
  if (w < 0.0f) w = 0.0f;
  if (w > 2000.0f) w = 2000.0f;
  return (int)(w + 0.5f);
}

// The flags word of the Indoor Bike Data packet for the current settings (sent first, low byte first)
uint16_t ftmsBikeDataFlags() {
  uint16_t flags = 0x0814;                         // cadence, total distance, elapsed time (bit 0 = 0: speed present)
  if (bleReportRes)   flags |= 0x0020;             // resistance level
  if (bleReportPower) flags |= 0x0040;             // estimated power
  return flags;
}

// Indoor Bike Data. Always: instantaneous speed, cadence, total distance, elapsed time. Optionally (settings):
// resistance level and estimated power. Field order follows the standard: speed, cadence, distance, resistance,
// power, elapsed time. Flag bits: 2 cadence, 4 distance, 5 resistance, 6 power, 11 elapsed time (bit 0 = 0: speed present).
void ftmsNotifyBikeData() {
  float kmh = speedMs * 3.6f;
  float cadence = cadenceFromSpeed(speedMs);
  uint16_t sp  = (uint16_t)constrain(kmh * 100.0f + 0.5f, 0.0f, 65535.0f);      // 0.01 km/h
  uint16_t cad = (uint16_t)constrain(cadence * 2.0f + 0.5f, 0.0f, 65535.0f);    // 0.5 rpm
  uint32_t dist = (uint32_t)tripMeters();
  if (dist > 0xFFFFFF) dist = 0xFFFFFF;                                          // metres, 24 bit
  uint16_t elapsed = ftmsElapsedSeconds();                                       // seconds

  float levelPct = (bleReportRes || bleReportPower) ? potToLevel((float)readPot()) : 0.0f;

  uint16_t flags = ftmsBikeDataFlags();

  uint8_t b[24];
  int n = 0;
  b[n++] = (uint8_t)(flags & 0xFF);  b[n++] = (uint8_t)(flags >> 8);
  b[n++] = (uint8_t)(sp & 0xFF);     b[n++] = (uint8_t)(sp >> 8);
  b[n++] = (uint8_t)(cad & 0xFF);    b[n++] = (uint8_t)(cad >> 8);
  b[n++] = (uint8_t)(dist & 0xFF);   b[n++] = (uint8_t)((dist >> 8) & 0xFF);  b[n++] = (uint8_t)((dist >> 16) & 0xFF);
  if (bleReportRes) {
    int res = (int)(levelPct * (float)resRepMax / 100.0f + 0.5f);
    if (FTMS_RESISTANCE_BYTES == 1) { b[n++] = (uint8_t)constrain(res, 0, 255); }
    else { b[n++] = (uint8_t)(res & 0xFF); b[n++] = (uint8_t)((res >> 8) & 0xFF); }
  }
  if (bleReportPower) {
    int w = estimatePowerW(cadence, levelPct);
    b[n++] = (uint8_t)(w & 0xFF);    b[n++] = (uint8_t)((w >> 8) & 0xFF);
  }
  b[n++] = (uint8_t)(elapsed & 0xFF); b[n++] = (uint8_t)(elapsed >> 8);
  chBikeData->setValue(b, n);
  chBikeData->notify();
  memcpy(lastBikeData, b, n);                      // keep a copy so the serial monitor can show exactly what was sent
  lastBikeDataLen = n;
  bikeDataCount++;
}

// Give a notify/indicate characteristic its CCCD (0x2902) unless it already has one
void bleAddCccd(BLECharacteristic *c) {
#if BLE_MANUAL_CCCD && !BLE_USE_NIMBLE                 // NimBLE adds it by itself
  if (c->getDescriptorByUUID(BLEUUID((uint16_t)0x2902)) == nullptr) c->addDescriptor(new BLE2902());
#else
  (void)c;
#endif
}

void bleInit() {
  BLEDevice::init(BLE_DEVICE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new FtmsServerCallbacks());

  // Fitness Machine Service. The second number is how many attribute entries are reserved for it: each characteristic
  // uses 2 and each notify/indicate descriptor 1 (19 in all). The library's default of 15 would drop the last ones.
#if BLE_USE_NIMBLE
  BLEService *svc = bleServer->createService(BLEUUID((uint16_t)0x1826));       // it counts the entries by itself
#else
  BLEService *svc = bleServer->createService(BLEUUID((uint16_t)0x1826), 30);
#endif

  // Fitness Machine Feature (read): cadence, total distance, elapsed time; targets: resistance (+ bike simulation)
  BLECharacteristic *chFeature = svc->createCharacteristic(BLEUUID((uint16_t)0x2ACC), BLE_PROP(READ));
  uint32_t machineFeatures = 0x00001006                                         // bit1 cadence, bit2 total distance, bit12 elapsed time
                           | (bleReportRes   ? 0x00000080 : 0)                    // bit7 resistance level
                           | (bleReportPower ? 0x00004000 : 0);                   // bit14 power measurement
  uint32_t targetFeatures  = 0x00000004 | (FTMS_ACCEPT_SIM_PARAMS ? (0x00002000 | 0x00000002) : 0);   // bit2 resistance, bit13 bike simulation, bit1 inclination
  uint8_t feat[8] = {
    (uint8_t)(machineFeatures), (uint8_t)(machineFeatures >> 8), (uint8_t)(machineFeatures >> 16), (uint8_t)(machineFeatures >> 24),
    (uint8_t)(targetFeatures),  (uint8_t)(targetFeatures >> 8),  (uint8_t)(targetFeatures >> 16),  (uint8_t)(targetFeatures >> 24)
  };
  chFeature->setValue(feat, 8);

  // Indoor Bike Data (notify)
  chBikeData = svc->createCharacteristic(BLEUUID((uint16_t)0x2AD2), BLE_PROP(NOTIFY));
  bleAddCccd(chBikeData);
#if BLE_USE_NIMBLE
  chBikeData->setCallbacks(new BikeDataCallbacks());
#endif

  // Supported Resistance Level Range (read): min, max, step in 0.1 units
  BLECharacteristic *chRange = svc->createCharacteristic(BLEUUID((uint16_t)0x2AD6), BLE_PROP(READ));
  uint8_t range[6] = { 0, 0, (uint8_t)(resSetMax & 0xFF), (uint8_t)(resSetMax >> 8),
                       (uint8_t)(FTMS_RES_STEP_X10 & 0xFF), (uint8_t)(FTMS_RES_STEP_X10 >> 8) };
  chRange->setValue(range, 6);

  // Supported Inclination Range (read): needed because apps may set an inclination. Min, max, step in 0.1 % units
  if (FTMS_ACCEPT_SIM_PARAMS) {
    BLECharacteristic *chIncl = svc->createCharacteristic(BLEUUID((uint16_t)0x2AD5), BLE_PROP(READ));
    const int16_t inclMin = (int16_t)lroundf(FTMS_GRADE_MIN_PCT * 10.0f), inclMax = (int16_t)lroundf(FTMS_GRADE_MAX_PCT * 10.0f);
    uint8_t incl[6] = { (uint8_t)(inclMin & 0xFF), (uint8_t)((uint16_t)inclMin >> 8),
                        (uint8_t)(inclMax & 0xFF), (uint8_t)((uint16_t)inclMax >> 8), 1, 0 };
    chIncl->setValue(incl, 6);
  }

  // Fitness Machine Control Point (write + indicate)
  // Write (the standard) AND write-without-response (some clients use it) are both accepted; answers come back as indications.
  chControl = svc->createCharacteristic(BLEUUID((uint16_t)0x2AD9),
                                        BLE_PROP(WRITE) | BLE_PROP(WRITE_NR) |
                                        BLE_PROP(INDICATE));
  chControl->setCallbacks(new FtmsControlCallbacks());
  bleAddCccd(chControl);

  // Fitness Machine Status (notify)
  chStatus = svc->createCharacteristic(BLEUUID((uint16_t)0x2ADA), BLE_PROP(NOTIFY));
  bleAddCccd(chStatus);

  // Training Status (read + notify): idle / manual mode
  chTraining = svc->createCharacteristic(BLEUUID((uint16_t)0x2AD3),
                                         BLE_PROP(READ) | BLE_PROP(NOTIFY));
  bleAddCccd(chTraining);
  uint8_t training0[2] = { 0x00, 0x01 };                                       // flags, status = idle
  chTraining->setValue(training0, 2);

#if BLE_USE_NIMBLE
  if (!bleServer->start()) BikeLog.println("BLE: the Bluetooth service did NOT start.");
#else
  svc->start();
  BikeLog.printf("BLE: notification descriptor (CCCD) present: bike data %s, control point %s, machine status %s, training status %s\n",
                chBikeData->getDescriptorByUUID(BLEUUID((uint16_t)0x2902)) ? "yes" : "NO",
                chControl->getDescriptorByUUID(BLEUUID((uint16_t)0x2902))  ? "yes" : "NO",
                chStatus->getDescriptorByUUID(BLEUUID((uint16_t)0x2902))   ? "yes" : "NO",
                chTraining->getDescriptorByUUID(BLEUUID((uint16_t)0x2902)) ? "yes" : "NO");
#endif

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLEUUID((uint16_t)0x1826));
#if BLE_USE_NIMBLE
  adv->enableScanResponse(true);
  adv->setName(BLE_DEVICE_NAME);
  bleNeedAdvertise = !BLEDevice::startAdvertising();   // bleLoop() tries again if it failed
#else
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
#endif
  BikeLog.printf("BLE FTMS ready: advertising as '%s' (indoor bike, %s, free memory %lu bytes).\n", BLE_DEVICE_NAME, BLE_USE_NIMBLE ? "NimBLE" : "Bluedroid", (unsigned long)ESP.getFreeHeap());
}

#if BLE_USE_NIMBLE
void bleChecks(uint32_t now) {
  static uint32_t badSeen = 0, fullSeen = 0;
  static int subC = -1, subD = -1;
  static bool quiet = false;
  static uint32_t quietSince = 0;
  if (subC != bleSubControl || subD != bleSubData) {
    subC = bleSubControl; subD = bleSubData;
    BikeLog.printf("BLE check: the app listens to: replies %s, bike data %s\n", subC > 0 ? "yes" : "no", subD > 0 ? "yes" : "no");
  }
  if (badSeen != bleReplyBad) { badSeen = bleReplyBad; BikeLog.printf("BLE check: a reply was not confirmed by the app (code %d)\n", bleBadCode); }
  if (fullSeen != bleQueueFull) { fullSeen = bleQueueFull; BikeLog.println("BLE check: a message was dropped, too many at once."); }
  if (!bleConnected || !gradeActive) { quiet = false; return; }
  bool silent = now - ftmsLastAtMs > 5000;
  if (silent && !quiet) {
    quietSince = ftmsLastAtMs;
    BikeLog.printf("BLE check: no message from the app for 5 s (so far %lu received, %lu replies confirmed, %lu failed)\n",
                  (unsigned long)bleWrites, (unsigned long)bleReplyOk, (unsigned long)bleReplyBad);
  } else if (!silent && quiet) BikeLog.printf("BLE check: messages are back after %lu s\n", (unsigned long)((now - quietSince) / 1000));
  quiet = silent;
}
#endif

// Call every loop
void bleLoop(uint32_t now) {
  if (bleConnected != bleWasConnected) {
    bleWasConnected = bleConnected;
    if (bleConnected) {
      BikeLog.printf("BLE: app connected. Bike data goes out once a second (first two bytes, the flags: %02X %02X = 0x%04X; resistance %s, estimated power %s).\n",
                    ftmsBikeDataFlags() & 0xFF, ftmsBikeDataFlags() >> 8, ftmsBikeDataFlags(), bleReportRes ? "ON" : "off", bleReportPower ? "ON" : "off");
      BikeLog.println("BLE: the app must SUBSCRIBE (notify) to Indoor Bike Data (2AD2) to receive it.");
      memLog("app connected");
    }
    else { ftmsControlGranted = false; gradeEnd(); BikeLog.println("BLE: app disconnected."); }
  }
  if (bleNeedAdvertise) {
    bleNeedAdvertise = false;                      // be visible again for the next connection
#if BLE_USE_NIMBLE
    if (!BLEDevice::startAdvertising()) bleNeedAdvertise = true;     // not possible yet: again next time
#else
    BLEDevice::startAdvertising();
#endif
  }

  FtmsWrite w;
  while (ftmsPop(w)) ftmsHandleWrite(w);
#if BLE_USE_NIMBLE
  bleChecks(millis());
#endif

  if (bleConnected && (now - lastBleNotify) >= FTMS_NOTIFY_MS) {
    lastBleNotify = now;
    ftmsNotifyBikeData();
  }
}
#endif  // ENABLE_BLE_FTMS

// ---- report of a calibration started from the setup page (the bike restarts afterwards, so it is kept in flash) ----
void saveCalReport(bool ok, const String& text) {
  prefs.begin("bikecfg", false);
  prefs.putInt("calOk", ok ? 1 : 0);
  prefs.putInt("calFresh", 1);
  prefs.putString("calRep", text);
  prefs.end();
}

void loadCalReport() {
  prefs.begin("bikecfg", false);
  calReportText = prefs.getString("calRep", "");
  calReportOk = prefs.getInt("calOk", 1) != 0;
  calReportFresh = prefs.getInt("calFresh", 0) != 0;
  if (calReportFresh) prefs.putInt("calFresh", 0);      // signal it only once
  prefs.end();
}

#if ENABLE_WEB
// Light signal at start-up after a calibration: solid for 3 s = fine, fast blinking = it did not finish
void signalCalReport() {
  if (!calReportFresh || calReportText.length() == 0) return;
  pinMode(PIN_STATUS_LED, OUTPUT);
  if (calReportOk) { digitalWrite(PIN_STATUS_LED, HIGH); delay(3000); }
  else { for (int i = 0; i < 12; i++) { digitalWrite(PIN_STATUS_LED, i % 2 == 0 ? HIGH : LOW); delay(250); } }
  digitalWrite(PIN_STATUS_LED, LOW);
  calReportFresh = false;
}
#endif

#if ENABLE_WEB
// Ten seconds of warning before the motor moves. The light blinks fast. Press the button (or turn the knob) to cancel.
bool calibrationCountdown(const char* why) {
  const char* how = knobHasButton ? "press the button" : "turn the knob";
  BikeLog.printf("\n%s The motor will move in 10 seconds: keep clear of the bike. To cancel, %s.\n", why, how);
  pinMode(PIN_STATUS_LED, OUTPUT);
  noInterrupts();
  int32_t base = encCount;                             // knob position now: turning it from here cancels
  interrupts();
  for (int i = 0; i < 100; i++) {
    digitalWrite(PIN_STATUS_LED, (i / 2) % 2 ? HIGH : LOW);
    delay(100);
    if (digitalRead(PIN_ENC_SW) == LOW) { digitalWrite(PIN_STATUS_LED, LOW); return false; }
    noInterrupts();
    int32_t c = encCount;
    interrupts();
    if (abs((int)(c - base)) >= COUNTS_PER_DETENT) { digitalWrite(PIN_STATUS_LED, LOW); return false; }
  }
  digitalWrite(PIN_STATUS_LED, HIGH);
  return true;
}

// The result of a calibration in plain words, for the web page
String calibrationText(bool ok) {
  if (!ok) return String(calNote) + " The calibration was not changed.";
  if (tunedEnds == (TUNED_LOW | TUNED_HIGH)) return String("The motor and the sensor work. The ends you set with Fine tune are kept: ") + String(calMin) + " and " + String(calMax) + ".";
  String text = String("The bike can now move between ") + String(calMin) + " and " + String(calMax) + ".";
  if (tunedEnds) text += String(" The ") + (tunedEnds == TUNED_LOW ? "low" : "high") + " end you set with Fine tune was kept.";
  if (calWarn[0]) text += String(" ") + calWarn;
  return text;
}

// Shown on the page now and after later restarts
void storeCalReport(bool ok, const String& text) {
  saveCalReport(ok, text);
  prefs.begin("bikecfg", false);
  prefs.putInt("calFresh", 0);                         // signalled right now, not again at the next start
  prefs.end();
  calReportText = text;
  calReportOk = ok;
}

void runBootCalibration() {
  calibrated = loadCalibration();                      // the previous calibration, for comparison
  bool ok = calibrate();
  const String text = calibrationText(ok);
  if (ok) {
    resetControlState((potMin + potMax) / 2.0f);
    resetLag();                                        // start learning the start-up lag afresh
    bootCalMoveToMid = true;
  } else {
    calibrated = loadCalibration();                    // keep working with the previous calibration, if there was one
    if (calibrated) resetControlState(readPot());
  }
  storeCalReport(ok, text);
  calReportFresh = true;
  signalCalReport();
}
#endif

// ======================================================================
// Settings (stored in flash) and the setup web page
//
// Every setting lives in the SETTINGS[] table: its range, its plain-language help text, and the live
// variable it controls. The web page is built from that table, so adding a setting later is one new row
// (plus its use in the code). Changes that affect safety (needsButton) are only applied after the user
// presses the button on the bike.
// ======================================================================
SettingDef SETTINGS[] = {
  { "hardMin", "Lowest safe position",
    "The lowest position the resistance motor may ever move to. Going lower could damage the sensor.",
    "counts", 0, 3000, &hardPotMin, HARD_POT_MIN_DEFAULT, true, GROUP_LIMITS },
  { "hardMax", "Highest safe position",
    "The highest position the resistance motor may ever move to. Going higher could damage the sensor.",
    "counts", 1000, 4095, &hardPotMax, HARD_POT_MAX_DEFAULT, true, GROUP_LIMITS },
  { "allowLo", "Stopping allowance at the lowest position",
    "How far the motor can still coast past the lowest position after it is told to stop. The bike keeps this much distance from the lowest safe position.",
    "counts", 20, 400, &allowLow, ALLOWANCE_LOW_DEFAULT, true, GROUP_LIMITS },
  { "allowHi", "Stopping allowance at the highest position",
    "How far the motor can still coast past the highest position after it is told to stop. The bike keeps this much distance from the highest safe position.",
    "counts", 20, 400, &allowHigh, ALLOWANCE_HIGH_DEFAULT, true, GROUP_LIMITS },

  { "travel", "Travel range",
    "How far the resistance goes from its start (lowest) end to its highest end. Calibration then only looks for the start and adds this. 0 means: drive to both ends to find them.",
    "counts", 0, 3800, &travelRange, TRAVEL_RANGE_DEFAULT, true, GROUP_LIMITS },

  { "bleRes", "Tell apps the resistance level",
    "Adds the current resistance to the data the bike sends to apps. QZ uses it. Switch it off if an app shows nonsense numbers.",
    "1 = on, 0 = off", 0, 1, &bleReportRes, FTMS_REPORT_RESISTANCE_DEFAULT, false, GROUP_APPS },
  { "blePwr", "Tell apps an estimated power",
    "The bike cannot measure power. This sends an ESTIMATE worked out from how fast you pedal and the resistance. It comes from a table measured on an Echelon bike, or from the two numbers below if the table is off.",
    "1 = on, 0 = off", 0, 1, &bleReportPower, FTMS_REPORT_POWER_DEFAULT, false, GROUP_APPS },
  { "pwrA", "Estimated power at the lowest resistance",
    "Used only when the measured table is off. Watts for every pedal turn per minute at 0 percent resistance, times 100. 50 means half a watt per rpm.",
    "x100 W per rpm", 0, 300, &pwrA, POWER_A_DEFAULT, false, GROUP_APPS },
  { "pwrB", "Extra estimated power for each 1 percent of resistance",
    "Used only when the measured table is off. Extra watts per pedal rpm for every 1 percent of resistance, times 1000. 30 means 0.03 W per rpm per percent.",
    "x1000 W per rpm", 0, 200, &pwrB, POWER_B_DEFAULT, false, GROUP_APPS },
  { "resSet", "Resistance an app sends for full resistance",
    "When an app sets the resistance, this number (in tenths) means 100 percent. 100 means the app sends 0 to 100 (10.0 on the Bluetooth side). Use 250 if it sends 0 to 25.0.",
    "tenths", 10, 255, &resSetMax, RES_SET_MAX_DEFAULT, false, GROUP_APPS },
  { "resRep", "Resistance number shown to apps for full resistance",
    "In the data sent to apps, 100 percent resistance is shown as this number. Use 100 if the app expects a percentage.",
    "number", 1, 255, &resRepMax, RES_REPORT_MAX_DEFAULT, false, GROUP_APPS },
  { "pwrTbl", "Estimate power from the measured table",
    "Uses power meter readings from an Echelon bike. Set to 0 to use the two numbers above instead.",
    "1 = table, 0 = two numbers", 0, 1, &pwrTable, POWER_TABLE_DEFAULT, false, GROUP_APPS },
  { "knobGrd", "Keep knob turns while an app sets the hills",
    "When an app sends the road grade, turning the knob makes the whole ride harder or easier, until you turn it back or the app disconnects. Set to 0 to let the app replace what you turned.",
    "1 = keep, 0 = app decides", 0, 1, &knobOnGrade, KNOB_ON_GRADE_DEFAULT, false, GROUP_APPS },
  { "grdAdj", "My normal for app hills",
    "Added to the resistance for every road grade an app sends. A flat road is 20 percent plus this. The button Make this my normal, shown above during a ride, fills it in from the knob. Not used when the app decides (the setting above is 0).",
    "percent, 0 = standard", GRADE_ADJUST_MIN, GRADE_ADJUST_MAX, &gradeAdjust, 0, false, GROUP_APPS },
};
const int N_SETTINGS = sizeof(SETTINGS) / sizeof(SETTINGS[0]);

// Check a proposed set of values (same order as SETTINGS[]). Returns nullptr if they are fine, otherwise
// a plain-language reason.
const char* validateSettings(const int* v) {
  static char msg[200];
  for (int i = 0; i < N_SETTINGS; i++) {
    if (v[i] < SETTINGS[i].minV || v[i] > SETTINGS[i].maxV) {
      if (SETTINGS[i].minV == 0 && SETTINGS[i].maxV == 1)       // an on/off switch
        snprintf(msg, sizeof(msg), "%s must be 1 (on) or 0 (off).", SETTINGS[i].label);
      else
        snprintf(msg, sizeof(msg), "%s must be between %d and %d.", SETTINGS[i].label, SETTINGS[i].minV, SETTINGS[i].maxV);
      return msg;
    }
  }
  int hMin = v[SET_HARD_MIN], hMax = v[SET_HARD_MAX], aLow = v[SET_ALLOW_LOW], aHigh = v[SET_ALLOW_HIGH];
  if (hMin >= hMax) return "The lowest safe position must be below the highest safe position.";
  for (int i = 0; i < N_SETTINGS; i++)
    if (SETTINGS[i].value == &travelRange && v[i] != 0 && v[i] < MIN_TRAVEL) {
      snprintf(msg, sizeof(msg), "Travel range must be 0 (find both ends) or at least %d.", MIN_TRAVEL);
      return msg;
    }
  int minRange = aLow + aHigh + MIN_TRAVEL;
  if (hMax - hMin < minRange) {
    snprintf(msg, sizeof(msg),
             "The safe range is too small. The lowest and highest positions must be at least %d apart (the two allowances plus %d).",
             minRange, MIN_TRAVEL);
    return msg;
  }
  return nullptr;
}

void loadSettings() {
  int v[N_SETTINGS];
  prefs.begin("bikecfg", true);
  for (int i = 0; i < N_SETTINGS; i++) v[i] = prefs.getInt(SETTINGS[i].key, SETTINGS[i].defaultV);
  prefs.end();
  if (validateSettings(v) == nullptr) {
    for (int i = 0; i < N_SETTINGS; i++) *SETTINGS[i].value = v[i];
  } else {
    BikeLog.println("Stored settings are not valid: using the factory defaults.");
  }
}

void saveSettings() {
  prefs.begin("bikecfg", false);
  for (int i = 0; i < N_SETTINGS; i++) prefs.putInt(SETTINGS[i].key, *SETTINGS[i].value);
  prefs.end();
}

#if ENABLE_WEB

// ======================================================================
// Wi-Fi and the web page
//
//  SETUP MODE   (entered by holding the button while switching on, by the 'setup' serial command, or automatically
//                when no home Wi-Fi is saved or the saved one cannot be joined at power-on):
//                the bike makes its own network "Bike-Setup" and shows ONE page where the home Wi-Fi name and password
//                are entered and tested. The motor and Bluetooth are off. Nothing else is changed here.
//  NORMAL MODE  the bike joins the saved home Wi-Fi and serves the full page at http://bike.local (or its address):
//                live values, safety limits, app settings, recalibration and a live log. Bluetooth keeps working.
//
// The web page is only served while the motor is idle (see webMotorIdle()): a slow phone can hold the program up for
// seconds, and the motor must never be left running unattended meanwhile.
// ======================================================================

// Radio power. Lower = smaller current spikes (helps weak USB supplies) but a shorter range. Options, high to low:
//   WIFI_POWER_19_5dBm, WIFI_POWER_15dBm, WIFI_POWER_11dBm, WIFI_POWER_8_5dBm, WIFI_POWER_5dBm, WIFI_POWER_2dBm
const wifi_power_t WIFI_TX_POWER = WIFI_POWER_15dBm;

// ---------------------------------------------------------------------
// The page of SETUP mode: only the home Wi-Fi
// ---------------------------------------------------------------------
const char SETUP_PAGE[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bike Wi-Fi setup</title>
<style>
body{font-family:system-ui,Arial,sans-serif;margin:0;background:#f2f4f7;color:#1b1f24}
main{max-width:34rem;margin:0 auto;padding:1rem}
h1{font-size:1.6rem;margin:.4rem 0 1rem}
h2{font-size:1.2rem;margin:.2rem 0 .6rem}
.box{background:#fff;border-radius:12px;padding:1rem;margin-bottom:1rem;box-shadow:0 1px 3px rgba(0,0,0,.12)}
.field{margin:1rem 0}
.field label{font-weight:600;display:block}
.help{color:#555;font-size:.9rem;margin:.2rem 0 .5rem}
.row{display:flex;gap:.5rem;align-items:center;flex-wrap:wrap}
input[type=text],input[type=password]{font-size:1.1rem;padding:.5rem;width:14rem;max-width:100%}
button{font-size:1.05rem;padding:.7rem 1rem;border:0;border-radius:10px;background:#1769e0;color:#fff}
button.secondary{background:#e3e7ee;color:#1b1f24}
button:disabled{opacity:.5}
.warn{background:#fff4d6;border:2px solid #e5a800}
.ok{background:#e3f6e6;border:2px solid #2e9d4a}
.bad{background:#fde7e7;border:2px solid #d33}
.note{border-radius:10px;padding:.6rem .8rem;margin:.6rem 0}
.spin{display:inline-block;width:1em;height:1em;margin-right:.5rem;vertical-align:-.15em;box-sizing:border-box;border:3px solid #e5a800;border-right-color:transparent;border-radius:50%;animation:spin 1s linear infinite}
@keyframes spin{to{transform:rotate(360deg)}}
[hidden]{display:none!important}
</style></head><body><main>
<h1>Bike Wi-Fi setup</h1>
<div id="conn" class="box bad" hidden>Lost connection to the bike. Check that your phone is still connected to the Bike-Setup Wi-Fi.</div>
<div id="why" class="box warn" hidden></div>
<div class="box">
<h2>Home Wi-Fi</h2>
<p class="help">Choose the Wi-Fi network at home that the bike should join. It only works with 2.4 GHz networks. Afterwards the bike's page opens from any phone or computer on that network, with live values and a log.</p>
<p id="saved" class="help"></p>
<div class="field"><label for="ssid">Network name</label>
<div class="row"><input id="ssid" type="text" maxlength="32" autocomplete="off" autocapitalize="off" spellcheck="false">
<button id="scan" class="secondary" type="button">Find networks</button></div>
<div id="busy" class="note warn" role="status" hidden><span class="spin"></span>Searching for networks. This takes a few seconds, please wait.</div>
<div id="netmsg" class="help" role="status"></div>
<div id="nets"></div></div>
<div class="field"><label for="pass">Password</label>
<div class="row"><input id="pass" type="password" maxlength="63" autocomplete="off">
<button id="show" class="secondary" type="button">Show</button></div>
<div class="help">Leave it empty only for a network that has no password.</div></div>
<button id="connect">Connect and save</button>
</div>
<div id="result" class="box" hidden></div>
<div class="box">
<button id="exit">Finish and restart the bike</button>
<p class="help">The bike joins the saved network when it starts.</p>
</div>
<div class="box">
<h2>Other options</h2>
<p><button id="ridenow" class="secondary">Ride now, without waiting</button></p>
<p class="help">Restarts the bike straight away. If a Wi-Fi network is saved, the bike keeps trying to join it in the background.</p>
<p><button id="btonly" class="secondary">Bluetooth only, do not ask again</button></p>
<p class="help">Forgets any saved Wi-Fi and stops this setup from opening by itself. To set up Wi-Fi later, hold the button while switching the bike on.</p>
<p><button id="forget" class="secondary" hidden>Forget the saved Wi-Fi</button></p>
</div>
</main>
<script>
const $=id=>document.getElementById(id);
const wait=ms=>new Promise(done=>setTimeout(done,ms));
let searching=false,polling=false,joining=false;
async function getJson(url,opts){const r=await fetch(url,opts);return r.json();}
async function askJson(url,ms){       // gives up after a while: during a search the bike misses some requests
  const c=new AbortController(),t=setTimeout(()=>c.abort(),ms);
  try{return await getJson(url,{signal:c.signal,cache:'no-store'});}finally{clearTimeout(t);}
}
function buttons(){$('connect').disabled=searching||joining;$('scan').disabled=searching||joining;$('scan').textContent=searching?'Searching ...':'Find networks';}
function show(msg,cls){const r=$('result');r.hidden=!msg;r.className='box '+(cls||'');r.textContent=msg||'';}
function strength(rssi){return rssi>-60?'strong':(rssi>-75?'good':'weak');}
async function poll(){
  if(polling||searching)return;
  polling=true;
  try{
    const s=await askJson('/api/wifi/status',6000);
    $('conn').hidden=true;
    if(s.why){$('why').hidden=false;$('why').textContent=s.why+(s.auto?' The bike opened this setup by itself. To ride without Wi-Fi, press the button on the bike or use "Ride now" below. Otherwise this setup ends by itself after a few minutes.':'');}
    else{$('why').hidden=true;}
    $('saved').textContent=s.saved?('Saved network: '+s.savedSsid):'No Wi-Fi saved yet.';
    $('forget').hidden=!s.saved;
    joining=(s.state==='connecting');buttons();
    if(s.state==='connecting')show('Trying to connect to '+s.ssid+' ... this can take up to 20 seconds, and this page may pause for a moment.','warn');
    else if(s.state==='ok')show('Connected to '+s.ssid+' and saved it. The bike was given the address '+s.ip+'. Now press "Finish and restart the bike", then open http://'+s.ip+' or http://bike.local on a phone or computer on that network.','ok');
    else if(s.state==='fail')show(s.msg,'bad');
  }catch(e){if(!searching)$('conn').hidden=false;}
  polling=false;
}
function showNets(list){
  const box=$('nets');box.textContent='';
  $('netmsg').textContent=list.length?'Tap your network:':'No networks found. Move the bike closer to the router, or type the name.';
  for(const n of list){
    const b=document.createElement('button');b.type='button';b.className='secondary';b.style.margin='.2rem .2rem 0 0';
    b.textContent=n.ssid+(n.open?' (open)':'')+' - '+strength(n.rssi);
    b.addEventListener('click',()=>{$('ssid').value=n.ssid;$('pass').focus();});
    box.appendChild(b);
  }
}
// One search at a time. The list stays on the page until the new one is ready.
async function search(fresh){
  if(searching||joining)return;
  searching=true;buttons();$('busy').hidden=false;$('netmsg').textContent='';
  const end=Date.now()+15000;let list=null,start=fresh;
  while(!list&&Date.now()<end){
    try{
      const r=await askJson('/api/wifi/scan'+(start?'?start=1':''),4000);
      if(r.scanning)start=false;
      else if(r.ready)list=r.nets;
      else start=true;                // nothing found yet, or the search failed: (re)start it
    }catch(e){}
    if(!list)await wait(700);
  }
  searching=false;buttons();$('busy').hidden=true;
  if(list)showNets(list);
  else $('netmsg').textContent='The search did not finish. Check that your phone is still on the Bike-Setup Wi-Fi and try again, or type the name.';
  poll();
}
async function connect(){
  const body=new URLSearchParams();body.append('ssid',$('ssid').value);body.append('pass',$('pass').value);
  try{const r=await getJson('/api/wifi/connect',{method:'POST',body:body});if(!r.ok)show(r.message,'bad');}
  catch(e){$('conn').hidden=false;}
  poll();
}
function ended(text){document.body.textContent=text;}
async function leave(url,args,question,text){
  if(!confirm(question))return;
  try{await getJson(url,{method:'POST',body:new URLSearchParams(args)});}catch(e){}
  ended(text);
}
$('scan').addEventListener('click',()=>search(true));
$('show').addEventListener('click',()=>{const p=$('pass');p.type=(p.type==='password')?'text':'password';$('show').textContent=(p.type==='password')?'Show':'Hide';});
$('connect').addEventListener('click',connect);
$('forget').addEventListener('click',async()=>{if(!confirm('Forget the saved Wi-Fi?'))return;try{await getJson('/api/wifi/forget',{method:'POST'});}catch(e){}poll();});
$('exit').addEventListener('click',()=>leave('/api/exit',{},'Restart the bike now?','The bike is restarting. You can close this page and reconnect your phone to your normal Wi-Fi.'));
$('ridenow').addEventListener('click',()=>leave('/api/wifi/skip',{forever:'0'},'Restart the bike and ride now?','The bike is restarting. You can close this page.'));
$('btonly').addEventListener('click',()=>leave('/api/wifi/skip',{forever:'1'},'Forget any saved Wi-Fi and use Bluetooth only?','The bike is restarting, with Bluetooth only. You can close this page.'));
search(false);setInterval(poll,1000);   // the bike already searched when it started: show that list
</script></body></html>
)rawliteral";

// ---------------------------------------------------------------------
// The page of NORMAL mode: live values, settings, recalibration, log
// ---------------------------------------------------------------------
const char BIKE_PAGE[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Exercise bike</title>
<style>
body{font-family:system-ui,Arial,sans-serif;margin:0;background:#f2f4f7;color:#1b1f24}
main{max-width:40rem;margin:0 auto;padding:1rem}
h1{font-size:1.6rem;margin:.4rem 0 1rem}
h2{font-size:1.2rem;margin:.2rem 0 .6rem}
.box{background:#fff;border-radius:12px;padding:1rem;margin-bottom:1rem;box-shadow:0 1px 3px rgba(0,0,0,.12)}
.field{margin:1rem 0}
.field label{font-weight:600;display:block}
.help{color:#555;font-size:.9rem;margin:.2rem 0 .5rem}
.row{display:flex;gap:.5rem;align-items:center;flex-wrap:wrap}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:.6rem 1rem}
.grid b{display:block;font-size:1.25rem}
input[type=number]{font-size:1.2rem;padding:.5rem;width:7rem}
.pair{display:flex;gap:1rem;flex-wrap:wrap}
.pair label{display:inline-flex;align-items:center;gap:.4rem;white-space:nowrap}
.pair input[type=number]{width:4.5rem;box-sizing:border-box}
button{font-size:1.05rem;padding:.7rem 1rem;border:0;border-radius:10px;background:#1769e0;color:#fff}
button.secondary{background:#e3e7ee;color:#1b1f24}
button:disabled{opacity:.5}
pre{background:#101418;color:#d6e2ee;font-size:.78rem;line-height:1.25;padding:.6rem;border-radius:8px;height:16rem;overflow:auto;white-space:pre-wrap;word-break:break-all;margin:.4rem 0}
.big{font-size:1.2rem;font-weight:600}
.warn{background:#fff4d6;border:2px solid #e5a800}
.ok{background:#e3f6e6;border:2px solid #2e9d4a}
.bad{background:#fde7e7;border:2px solid #d33}
#bar{position:fixed;left:0;right:0;bottom:0;z-index:9;max-height:60vh;overflow:auto;padding:0 1rem;pointer-events:none}
#bar .box{max-width:38rem;margin:0 auto .6rem;pointer-events:auto;box-shadow:0 2px 12px rgba(0,0,0,.35)}
#bar p{margin:.4rem 0}
[data-t],[data-s]{padding:.7rem .65rem}
[hidden]{display:none!important}
</style></head><body><main>
<h1>Exercise bike</h1>
<div id="recalbox" class="box">
<h2>Calibration</h2>
<p class="big" id="calstat">...</p>
<div id="calrep" class="box" hidden></div>
<p class="help">Teaches the bike how far the resistance motor can travel. Needed once, and again after changing the safety limits or after a repair. <b>Fine tune</b> lets you set the low or the high end yourself, as far as the safety limits allow.</p>
<div class="row" id="calbtns"><button id="recal">Recalibrate...</button><button id="tune" class="secondary">Fine tune...</button></div>
<div id="tuneask" hidden>
<p>Which end do you want to set? The other one stays as it is.</p>
<div class="row"><button data-s="low" id="tlow"></button><button data-s="high" id="thigh"></button><button id="tuneno" class="secondary">Close</button></div>
<p class="help">Then press the button on the bike. The motor goes to that end, and you move it from there.</p>
</div>
<div id="tunebox" hidden>
<p class="big" id="tunetitle"></p>
<p>Sensor reading now: <b id="tunepot">-</b>. Hard limits: <span id="tunehard"></span>.</p>
<div class="row"><button data-t="A">&lt;&lt;</button><button data-t="a">&lt; lighter</button><button data-t="b">heavier &gt;</button><button data-t="B">&gt;&gt;</button></div>
<p class="help">Or turn the knob, or use the left and right arrow keys (with Shift: big steps). Stop if the mechanism strains.</p>
<p id="tunenext"></p>
<div class="row" style="margin-top:.6rem"><button data-t="save">Save this end</button><button data-t="cancel" class="secondary">Cancel</button></div>
</div>
<div id="calask" hidden>
<p>1. Nobody on the bike, and hands clear: the motor moves through its whole range.</p>
<div id="calpwr"><p>2. Check the motor power, 30 to 100 %: <input type="number" id="c_pwr" min="30" max="100"></p>
<p class="help">Too low and the motor does not move. Too high can strain it if its supply is above 8 V. This is saved as the motor power of the bike.</p></div>
<p id="calkeep"><label><input type="checkbox" id="c_keep" checked> <span id="calkeept"></span></label></p>
<div class="row"><button id="calgo">Continue</button><button id="calno" class="secondary">Close</button></div>
<p class="help" id="recalhelp">Then confirm at the bike. It starts 10 seconds later and takes about a minute.</p>
</div>
</div>
<div class="box">
<h2>Button and passwords</h2>
<p class="help">Part of setup: during first-time setup (bottom of the page) these are saved by 'Finish and save'. Later, change them here and confirm at the bike.</p>
<p>Push button fitted <select id="o_btn"><option value="1">yes</option><option value="0">no</option></select> <span id="o_seen" class="help"></span></p>
<p>New password for the Bike-Setup network, 8 or more characters (empty = no change) <input type="password" id="o_apPass" maxlength="63" autocomplete="new-password"> <span id="o_apDef" class="help"></span></p>
<p>New password for this page, user name bike (empty = no change) <input type="password" id="o_webPass" maxlength="32" autocomplete="new-password"> <label><input type="checkbox" id="o_webOff"> remove the page password</label> <span id="o_webPw" class="help"></span></p>
<details>
<summary>Advanced: motor tuning</summary>
<p class="help">The defaults suit most builds. Change these only if the motor stalls, hums or overshoots.</p>
<p>Motor control <select id="o_ctrl"><option value="2">Variable power (PWM)</option><option value="1">Full power only</option></select></p>
<p>Motor power, 30 to 100 % (lower it if the motor supply is above 8 V; variable power only) <input type="number" id="o_pwr" min="30" max="100"></p>
<p>Minimum motor power, 80 to 255 (raise it if the motor hums or stalls)</p>
<div class="pair"><label>Up <input type="number" id="o_minUp" min="80" max="255"></label><label>Down <input type="number" id="o_minDn" min="80" max="255"></label></div>
<p>Braking, 0 to 600 (raise it if the motor overshoots)</p>
<div class="pair"><label>Up <input type="number" id="o_tauUp" min="0" max="600"></label><label>Down <input type="number" id="o_tauDn" min="0" max="600"></label></div>
</details>
<button id="o_save">Save options</button>
</div>
<div class="box">
<h2>Right now</h2>
<div class="grid">
<div>Speed<b id="st_speed">-</b></div><div>Cadence<b id="st_cad">-</b></div>
<div>Resistance<b id="st_level">-</b></div><div>Estimated power<b id="st_pwr">-</b></div>
<div>Sensor / target<b id="st_pos">-</b></div><div>Bluetooth<b id="st_ble">-</b></div>
<div>Wi-Fi signal<b id="st_rssi">-</b></div><div>Running for<b id="st_up">-</b></div>
</div>
<div id="gradebox" hidden>
<p>App ride: <b id="gradetext"></b></p>
<button id="gradenormal" hidden>Make this my normal</button>
<p class="help" id="gradehelp" hidden>Saves what you added with the knob for every app ride. The resistance does not change now.</p>
</div>
<p class="help" id="st_extra"></p>
</div>
<div class="box">
<h2>Safety limits</h2>
<p class="help">These stop the resistance motor from moving too far and damaging the sensor. Only change them if you know the sensor's safe range.</p>
<div id="fields">Loading the settings...</div>
<p>Sensor reading right now: <b id="pot">...</b></p>
<button id="save" disabled>Save changes</button>
<p class="help" id="confirmhelp">Changes to the safety limits must be confirmed at the bike.</p>
</div>
<div class="box">
<h2>Apps and Bluetooth (for example QZ)</h2>
<p class="help">What the bike tells phone apps over Bluetooth. These need no confirmation at the bike. Some of them (the advertised features and resistance range) are only picked up by an app when the bike next starts.</p>
<div id="fields2">Loading the settings...</div>
<button id="saveApps" disabled>Save app settings</button>
</div>
<div class="box">
<h2>Live log</h2>
<p class="help">Everything the bike prints on its serial monitor. The motor lines pause while the motor moves and catch up afterwards.</p>
<pre id="log"></pre>
<form id="cmdform" class="row" autocomplete="off">
<input type="text" id="cmd" maxlength="32" placeholder="Type a command, e.g. help" autocapitalize="off" autocorrect="off" spellcheck="false" style="flex:1;min-width:8rem;font-size:1.05rem;padding:.5rem">
<button id="cmdsend" type="submit">Send</button>
</form>
<p class="help">The same commands as the serial monitor ('help' lists them; note that h alone moves the motor to the high limit). Changing the safety limits and recalibrating are not done with commands: use the boxes above, which are confirmed at the bike. Up arrow repeats the last command.</p>
<div class="row">
<button id="logclear" class="secondary" type="button">Clear</button>
<a href="/log.txt"><button class="secondary" type="button">Download</button></a>
<label><input type="checkbox" id="logfollow" checked> Follow</label>
</div>
</div>
<div class="box">
<h2>Wi-Fi and restart</h2>
<p class="help">To change the Wi-Fi network, hold the button while switching the bike on, then join the Bike-Setup network with a phone.</p>
<button id="restart" class="secondary">Restart the bike</button>
</div>
<div id="wizbox" class="box">
<h2>First-time setup and factory reset</h2>
<div id="wizintro">
<p class="help"><b>Optional.</b> A standard bike calibrates itself on its first start and needs no setup. Run this only if your motor, sensor, knob or magnets differ. Nobody should be on the bike. You confirm at the bike before anything moves.</p>
<p class="help">Factory reset erases the setup, the limits and the calibration. Wi-Fi and the motor power are kept.</p>
<div class="row"><button id="wizstart">Start setup</button><button id="wizreset">Factory reset...</button></div>
</div>
<div id="wizsteps" hidden>
<p><b>1. Position sensor.</b> It reads <b id="wizpot">-</b>. It should be between 150 and 3800 and change when the motor moves.</p>
<p><b>2. Knob.</b> Press Start, turn the knob a few clicks clockwise, then press 'I turned it'. After that the knob moves the motor in small steps.</p>
<div class="row"><button data-w="knobstart">Start</button><button data-w="knobdone">I turned it</button><span id="wizknob">not checked</span></div>
<p><b>3. Heaviest position</b> (leave 3 and 4 to keep the standard range). Get close with the buttons, then fine tune with the knob (clockwise = heavier on a standard bike). Stop a little short of where the mechanism hits its stop, and save.</p>
<div class="row"><button data-w="A">&lt;&lt; big</button><button data-w="a">&lt; small</button><button data-w="b">small &gt;</button><button data-w="B">big &gt;&gt;</button></div>
<div class="row"><button data-w="heavy">Save as HEAVIEST</button><span id="wizheavy">not saved</span></div>
<p><b>4. Lightest position.</b> The same way, to the lightest resistance, and save it. The bike stays there, ready for pedaling in the next step.</p>
<div class="row"><button data-w="light">Save as LIGHTEST</button><span id="wizlight">not saved</span></div>
<p><b>5. Speed sensor</b> (optional). Press Start counting, pedal exactly 10 full turns, then stop.</p>
<div class="row"><button data-w="pedalstart">Start counting</button><button data-w="pedaldone">I have done 10</button><span id="wizpulses">not counted</span></div>
<p>Distance counted for one pedal turn, in cm (500 is typical): <input type="number" id="wizdist" min="50" max="2000" style="width:6rem"></p>
<div class="row"><button data-w="finish">Finish and save</button><button data-w="cancel">Cancel setup</button></div>
</div>
</div>
</main>
<div id="bar" role="status">
<div id="conn" class="box bad" hidden>Lost connection to the bike. It may be restarting, or busy moving the motor. This page reconnects by itself.</div>
<div id="fault" class="box bad" hidden></div>
<div id="calnow" class="box warn" hidden>
<div class="big" id="caltitle"></div>
<p id="caltext"></p>
<button id="calcancel" class="secondary">Cancel</button>
</div>
<div id="pending" class="box warn" hidden>
<div class="big" id="ptitle"></div>
<p id="ptext"></p>
<button id="cancel" class="secondary">Cancel</button>
</div>
<div id="result" class="box" hidden><p id="rtext"></p><button id="rok" class="secondary">OK</button></div>
</div>
<script>
const $=id=>document.getElementById(id);
let schema=[],lastShown='',lastPot=null,lastState=null,localMsg='',calEnd=0,wizOn=false,tuneWas=0,tuneBusy=false;
const limit=()=>window.AbortSignal&&AbortSignal.timeout?AbortSignal.timeout(15000):undefined;
async function getJson(url,opts){const r=await fetch(url,opts||{signal:limit()});return r.json();}
// Messages are shown in a bar at the bottom of the screen, so they are seen wherever the page is scrolled to
function fit(){document.body.style.paddingBottom=$('bar').offsetHeight+'px';}
function showResult(text,ok){$('result').hidden=!text;$('rtext').textContent=text||'';$('result').className='box '+(ok?'ok':'bad');fit();}
function say(text){localMsg=text||'';showResult(localMsg,false);}
// The countdown runs here too: the bike does not answer while it calibrates
function showCal(){
  const on=calEnd>0,left=Math.ceil((calEnd-Date.now())/1000);
  $('calnow').hidden=!on;
  if(on){
    $('caltitle').textContent=left>0?('Calibration starts in '+left+(left===1?' second':' seconds')):'Calibrating now';
    $('caltext').textContent=left>0?('Keep clear of the bike. Do not press the button again: that cancels it (so does turning the knob).'):'The motor is moving: keep clear. The result is shown here when it is done, usually within a minute.';
    $('calcancel').hidden=left<=0;
  }
  fit();
}
setInterval(()=>{if(calEnd)showCal();},500);
const calQuiet=()=>calEnd>0&&Date.now()>calEnd&&Date.now()<calEnd+12000;
function lost(){$('conn').hidden=calEnd>0&&Date.now()<calEnd+120000;fit();}
function buildFields(){
  $('fields').textContent='';$('fields2').textContent='';
  for(const s of schema){
    const d=document.createElement('div');d.className='field';
    const l=document.createElement('label');l.textContent=s.label;l.htmlFor='f_'+s.key;
    const h=document.createElement('div');h.className='help';h.textContent=s.help;
    const row=document.createElement('div');row.className='row';
    const inp=document.createElement('input');inp.type='number';inp.id='f_'+s.key;inp.min=s.min;inp.max=s.max;inp.step=1;inp.value=s.value;
    const u=document.createElement('span');u.textContent=s.unit+' ('+s.min+' to '+s.max+')';
    row.appendChild(inp);row.appendChild(u);
    if(s.key==='hardMin'||s.key==='hardMax'){
      const b=document.createElement('button');b.className='secondary';b.type='button';b.textContent='Use current reading';
      b.addEventListener('click',()=>{if(lastPot!==null)inp.value=lastPot;});
      row.appendChild(b);
    }
    d.appendChild(l);d.appendChild(h);d.appendChild(row);(s.group===1?$('fields2'):$('fields')).appendChild(d);
  }
}
async function loadSchema(){const l=await getJson('/api/schema');if(l.length){schema=l;buildFields();}}
function fmtUp(sec){const h=Math.floor(sec/3600),m=Math.floor((sec%3600)/60);return h>0?(h+' h '+m+' min'):(m>0?(m+' min '+(sec%60)+' s'):(sec+' s'));}
async function poll(){
  try{
    const s=await getJson('/api/state');
    lastState=s;calEnd=s.calIn>=0?Date.now()+s.calIn*1000:0;showCal();
    $('conn').hidden=true;
    lastPot=s.pot;$('pot').textContent=s.pot;
    $('st_speed').textContent=s.kmh.toFixed(1)+' km/h';
    $('st_cad').textContent=Math.round(s.cad)+' rpm';
    $('st_level').textContent=s.level>=0?(Math.round(s.level)+' %'):'not calibrated';
    $('st_pwr').textContent=s.pwr>=0?(s.pwr+' W'):'off';
    $('st_pos').textContent=s.pot+' / '+Math.round(s.target);
    $('st_ble').textContent=s.ble<0?'not built in':(s.ble?'app connected':'no app');
    $('st_rssi').textContent=s.rssi+' dBm';
    $('st_up').textContent=fmtUp(s.up);
    $('st_extra').textContent='Free memory '+s.heap+' bytes. Address '+s.ip+'. Firmware '+s.fw+'.';
    showGrade(s.grade);
    $('fault').hidden=!s.fault;
    if(s.fault)$('fault').textContent='The motor has been stopped because of a problem (see the log on this page). To clear it: '+s.faultHint+'.';
    $('pending').hidden=!s.pending;
    if(s.pending){
      if(s.how==='either'){
        $('ptitle').textContent='Now press the button on the bike';
        $('ptext').textContent='No button? Turn the knob '+s.clicks+' clicks (done: '+s.got+'). '+s.secs+' seconds left.';
      }else if(s.how==='knob'){
        $('ptitle').textContent='Now turn the knob on the bike '+s.clicks+' clicks to the '+s.dir;
        $('ptext').textContent='Done: '+s.got+' of '+s.clicks+'. '+s.secs+' seconds left. Nothing is changed unless you do this.';
      }else{
        $('ptitle').textContent='Now press the button on the bike';
        $('ptext').textContent='Press it once to confirm. '+s.secs+' seconds left. Nothing is changed unless you press it.';
      }
      if(s.kind==='tune')$('ptext').textContent+=' The motor then goes to the '+s.tuneEnd+' end: keep hands clear of the mechanism.';
    }
    if(s.how==='knob'){$('confirmhelp').textContent='Changes to the safety limits must be confirmed by turning the knob on the bike.';$('recalhelp').textContent='Then confirm by turning the knob on the bike. It starts 10 seconds later and takes about a minute.';}
    else{$('confirmhelp').textContent='Changes to the safety limits must be confirmed by pressing the button on the bike.';$('recalhelp').textContent='Then press the button on the bike once to confirm. It starts 10 seconds later and takes about a minute.';}
    $('save').disabled=s.pending||!schema.length;$('saveApps').disabled=!schema.length;$('recal').disabled=$('calgo').disabled=s.pending||s.calIn>=0;$('tune').disabled=s.pending||s.calIn>=0||!s.calibrated||s.fault;showTune(s);
    const ends=s.tune?s.cal:s.lim,ft=b=>s.tuned&b?' (fine-tuned)':'';$('calstat').textContent=s.calibrated?('Calibrated. Low end '+ends[0]+ft(1)+', high end '+ends[1]+ft(2)+'.'):'Not calibrated yet: the resistance motor stays off.';$('calpwr').hidden=s.opt.ctrl!==2;
    $('calkeep').hidden=!s.tuned;$('calkeept').textContent='Keep '+(s.tuned===3?'both ends':s.tuned===1?'the low end':'the high end')+' I set with Fine tune ('+(s.tuned===3?s.cal.join(' and '):s.cal[s.tuned===1?0:1])+'). Untick to let the bike find '+(s.tuned===3?'them':'it')+' again.';
    showOpts(s.opt);$('o_save').hidden=s.wiz.on;$('o_save').disabled=s.pending;
    const w=s.wiz;
    $('wizintro').hidden=w.on;$('wizsteps').hidden=!w.on;
    $('recalbox').hidden=w.on;$('wizstart').disabled=s.pending;$('wizreset').disabled=s.pending;
    if(w.on&&!wizOn)$('wizbox').scrollIntoView({behavior:'smooth'});
    wizOn=w.on;
    if(w.on){
      $('wizpot').textContent=s.pot;
      $('wizlight').textContent=w.light>=0?('saved at '+w.light):'not saved';
      $('wizheavy').textContent=w.heavy>=0?('saved at '+w.heavy):'not saved';
      $('wizknob').textContent=w.knob?'checked':'not checked';
      $('wizpulses').textContent=w.counting?'counting...':(w.pulses?(w.pulses+' pulses in 10 turns'):'not counted');
      if(document.activeElement!==$('wizdist')&&!$('wizdist').value)$('wizdist').value=w.dist;
    }
    const cr=$('calrep');
    if(s.calReport){cr.hidden=false;cr.textContent='Last calibration: '+s.calReport;cr.className='box '+(s.calOk?'ok':'bad');}
    else{cr.hidden=true;}
    if(!localMsg)showResult(s.result,s.ok);
    if(!s.result)lastShown='';
    else if(s.ok&&s.result!==lastShown){lastShown=s.result;await loadSchema();}
    fit();
  }catch(e){lost();}
}
async function stage(body){
  say('');
  try{
    const r=await getJson('/api/stage',{method:'POST',body:body});
    if(!r.ok){say(r.message);}
    poll();
  }catch(e){lost();}
}
async function save(){
  if(!confirm('Change the safety limits? You will then need to confirm at the bike.'))return;
  const body=new URLSearchParams();
  for(const s of schema)if(s.group!==1)body.append(s.key,$('f_'+s.key).value);
  await stage(body);
}
function showGrade(g){
  const on=!!(g&&g.on);$('gradebox').hidden=!on;if(!on)return;
  const total=Math.max(0,Math.min(100,g.app+g.knob));
  $('gradetext').textContent=g.knob?('app '+g.app+' % '+(g.knob<0?'- ':'+ ')+'knob '+Math.abs(g.knob)+' % = '+total+' %'):('app '+total+' %');
  $('gradenormal').hidden=$('gradehelp').hidden=!g.knob;
}
async function makeNormal(){
  say('');
  try{
    const r=await getJson('/api/normal',{method:'POST'});
    if(r.ok){const f=$('f_grdAdj');if(f)f.value=r.value;}
    else{say(r.message);}
    poll();
  }catch(e){lost();}
}
async function saveApps(){
  say('');
  const body=new URLSearchParams();
  for(const s of schema)if(s.group===1)body.append(s.key,$('f_'+s.key).value);
  try{
    const r=await getJson('/api/save',{method:'POST',body:body});
    if(!r.ok){say(r.message);}
    poll();
  }catch(e){lost();}
}
function showTune(s){
  const on=s.tune>0,low=s.tune===1;
  $('tunebox').hidden=!on;
  if(on){
    $('calask').hidden=$('tuneask').hidden=$('calbtns').hidden=true;
    $('tunetitle').textContent='Setting the '+(low?'LOW':'HIGH')+' end ('+(low===s.rises?'lightest':'heaviest')+'): '+s.lim[low?0:1];
    $('tunepot').textContent=s.pot;$('tunehard').textContent=s.hard[0]+' to '+s.hard[1];
    $('tunenext').textContent=s.opt.btn?'Press the button on the bike to save this end.':'When it is right, press Save this end.';
    if(!tuneWas)$('recalbox').scrollIntoView({behavior:'smooth'});
  }else if(tuneWas)$('calbtns').hidden=false;
  tuneWas=s.tune;
}
async function tune(action,end){
  if(tuneBusy)return;tuneBusy=true;say('');
  try{
    const r=await getJson('/api/tune',{method:'POST',body:new URLSearchParams(end?{action:action,end:end}:{action:action})});
    if(!r.ok)say(r.message);else if(end)closeRecal();
    await poll();
  }catch(e){lost();}
  tuneBusy=false;
}
document.querySelectorAll('[data-t]').forEach(b=>b.addEventListener('click',()=>tune(b.dataset.t)));
document.addEventListener('keydown',e=>{
  if(!tuneWas||/^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)||(e.key!=='ArrowLeft'&&e.key!=='ArrowRight'))return;
  e.preventDefault();const k=e.key==='ArrowLeft'?'a':'b';tune(e.shiftKey?k.toUpperCase():k);
});
function askRecal(){
  if(lastState)$('c_pwr').value=lastState.opt.pwr;
  $('c_keep').checked=true;$('calask').hidden=false;$('calbtns').hidden=true;
}
function closeRecal(){$('calask').hidden=$('tuneask').hidden=true;$('calbtns').hidden=false;}
async function recal(){
  const body=new URLSearchParams();
  body.append('action','recal');
  if(!$('calpwr').hidden)body.append('pwr',$('c_pwr').value);
  if(!$('calkeep').hidden&&!$('c_keep').checked)body.append('keep','0');
  await stage(body);
  if(!localMsg)closeRecal();
}
const optKeys=['ctrl','btn','pwr','minUp','minDn','tauUp','tauDn'];
let optShown='',seenShown=false;
function showOpts(o){
  const now=optKeys.map(k=>o[k]).join();
  if(now!==optShown){optShown=now;for(const k of optKeys)$('o_'+k).value=o[k];}
  if(o.seen&&!seenShown){seenShown=true;$('o_btn').value='1';}
  $('o_seen').textContent=o.seen?'(a press has been detected)':'(press it once so the bike can detect it)';
  $('o_apDef').textContent=o.apDef?'Still the built-in one: please change it.':'';
  $('o_webPw').textContent=o.webPw?'A page password is set.':'No page password is set.';
}
function optBody(body){
  for(const k of optKeys)body.append(k,$('o_'+k).value);
  body.append('apPass',$('o_apPass').value);body.append('webPass',$('o_webPass').value);
  body.append('webOff',$('o_webOff').checked?'1':'0');
}
function clearPasswords(){$('o_apPass').value='';$('o_webPass').value='';$('o_webOff').checked=false;}
async function saveOpts(){
  say('');
  const body=new URLSearchParams();optBody(body);
  try{
    const r=await getJson('/api/opts',{method:'POST',body:body});
    if(!r.ok)say(r.message);else clearPasswords();
    await poll();
  }catch(e){lost();}
}
$('o_save').addEventListener('click',saveOpts);
let wizBusy=false;
async function wiz(action){
  if(wizBusy)return;wizBusy=true;
  const body=new URLSearchParams();body.append('action',action);
  if(action==='finish'){if($('wizdist').value)body.append('dist',$('wizdist').value);optBody(body);}
  try{
    const r=await getJson('/api/wiz',{method:'POST',body:body});
    if(!r.ok)say(r.message);
    else{
      localMsg='';
      if(action==='finish')clearPasswords();
      if(r.message&&action.length>1&&!/^(start|reset|finish|cancel)$/.test(action)){localMsg=r.message;showResult(r.message,true);}
    }
    await poll();
  }catch(e){lost();}
  wizBusy=false;
}
document.querySelectorAll('[data-w]').forEach(b=>b.addEventListener('click',()=>wiz(b.dataset.w)));
$('wizstart').addEventListener('click',()=>wiz('start'));
$('wizreset').addEventListener('click',()=>{if(confirm('Erase the setup, limits and calibration of this bike? Wi-Fi details and the motor power are kept.'))wiz('reset');});
let logNext=0,logBusy=false;const dec=new TextDecoder();
async function pollLog(){
  if(logBusy)return;logBusy=true;
  try{
    const r=await fetch('/api/log?from='+logNext,{cache:'no-store',signal:limit()});
    const next=parseInt(r.headers.get('X-Next')||'0',10);
    const gap=r.headers.get('X-Gap')==='1';
    const buf=await r.arrayBuffer();
    const el=$('log');
    let t=el.textContent;
    if(gap&&logNext>0)t+='\n--- the bike restarted, or some output was missed ---\n';
    if(buf.byteLength)t+=dec.decode(buf,{stream:true});
    if(t.length>40000)t=t.slice(t.length-30000);
    if(t!==el.textContent){el.textContent=t;if($('logfollow').checked)el.scrollTop=el.scrollHeight;}
    logNext=next;
    if(r.headers.get('X-More')==='1'){logBusy=false;return pollLog();}
  }catch(e){}
  logBusy=false;
}
$('save').addEventListener('click',save);
$('recal').addEventListener('click',askRecal);
$('tune').addEventListener('click',()=>{
  const s=lastState;if(!s)return;
  $('tlow').textContent='Low end ('+(s.rises?'lightest':'heaviest')+')';$('thigh').textContent='High end ('+(s.rises?'heaviest':'lightest')+')';
  $('tuneask').hidden=false;$('calbtns').hidden=true;
});
document.querySelectorAll('[data-s]').forEach(b=>b.addEventListener('click',()=>tune('start',b.dataset.s)));
$('tuneno').addEventListener('click',closeRecal);
$('calgo').addEventListener('click',recal);
$('calno').addEventListener('click',closeRecal);
$('rok').addEventListener('click',async()=>{say('');try{await getJson('/api/cancel',{method:'POST',body:new URLSearchParams({seen:'1'})});}catch(e){}poll();});
$('saveApps').addEventListener('click',saveApps);
$('gradenormal').addEventListener('click',makeNormal);
for(const c of ['cancel','calcancel'])$(c).addEventListener('click',async()=>{try{await getJson('/api/cancel',{method:'POST'});}catch(e){}poll();});
$('logclear').addEventListener('click',()=>{$('log').textContent='';});
$('restart').addEventListener('click',async()=>{
  if(!confirm('Restart the bike now?'))return;
  try{await getJson('/api/exit',{method:'POST'});}catch(e){}
  $('conn').hidden=false;fit();
});

var cmdHist=[],cmdAt=0;
function cmdErr(m){say(m);}
$('cmdform').addEventListener('submit',async function(e){
  e.preventDefault();
  const t=$('cmd').value.trim();if(!t)return;
  cmdHist.push(t);cmdAt=cmdHist.length;$('cmd').value='';
  try{const r=await fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'line='+encodeURIComponent(t)});
    const j=await r.json();if(!j.ok){cmdErr(j.message||'The command was not accepted.');}else{setTimeout(pollLog,300);}
  }catch(x){cmdErr('The bike did not answer. It may be busy moving the motor: try again in a moment.');}
});
$('cmd').addEventListener('keydown',function(e){
  if(e.key==='ArrowUp'&&cmdHist.length){cmdAt=Math.max(0,cmdAt-1);$('cmd').value=cmdHist[cmdAt]||'';e.preventDefault();}
  else if(e.key==='ArrowDown'&&cmdHist.length){cmdAt=Math.min(cmdHist.length,cmdAt+1);$('cmd').value=cmdHist[cmdAt]||'';e.preventDefault();}
});
// One request at a time: the bike has little memory and answers one browser after the other. Nothing is asked while the page is hidden.
async function refresh(){
  if(!document.hidden&&!calQuiet()){
    if(!schema.length)try{await loadSchema();}catch(e){}
    await poll();await pollLog();
  }
  setTimeout(refresh,1000);
}
refresh();
</script></body></html>
)rawliteral";

// ---------------------------------------------------------------------
// State of the web part
// ---------------------------------------------------------------------
WebServer webServer(80);
DNSServer dnsServer;
int      pendingVals[N_SETTINGS];
bool     pendingActive = false;
uint32_t pendingUntil = 0;
String   lastResult = "";
bool     lastResultOk = true;
uint32_t setupLastActivity = 0;
uint32_t restartAt = 0;
uint32_t ledSolidUntil = 0;
int      pendingKind = PEND_LIMITS;
int      confirmDir = 1;                   // knob-only: +1 = clockwise (right), -1 = counter-clockwise (left)
int      confirmClicks = 0;                // knob-only: clicks the page asked for
int32_t  pendingBaseDetent = 0;            // knob position when the confirmation was requested

String   wifiSsid, wifiPass;               // the saved home Wi-Fi (empty name = none)
bool     wifiDisabled = false;             // the owner chose "Bluetooth only": do not open setup by itself
bool     autoSetup = false;                // this setup session opened by itself (no / unusable Wi-Fi)
String   setupWhy = "";                    // why, in plain words (shown on the setup page)
bool     webOn = false;                    // Wi-Fi + web page running in this (normal) session
bool     webRoutesDone = false;
bool     webWasUp = false;
uint32_t webLastTry = 0;
bool     ledPendingShown = false;

enum WifiTest { WT_IDLE, WT_CONNECTING, WT_OK, WT_FAIL };    // setup page: trying a network the owner entered
int      wtState = WT_IDLE;
String   wtSsid, wtPass, wtMsg, wtIp;
uint32_t wtStarted = 0;
volatile uint8_t wtReason = 0;                  // why the router turned the bike away (from the Wi-Fi driver), 0 = nothing reported
bool wtRetried = false;

String   scanNets = "";                         // setup page: the networks found by the last search (JSON list)
bool     scanReady = false;                     // a search has finished, scanNets is valid
bool     scanWanted = false;                    // start a search soon (after the reply has reached the phone)
bool     scanRunning = false;
uint32_t scanAskedAt = 0, scanDoneAt = 0;

// What the Wi-Fi driver says about a failed join (shown to the owner and written in the log)
const char* wifiReasonText(uint8_t r) {
  switch (r) {
    case 2: case 15: case 204: case 202: return "the router refused the password (or the security type)";
    case 201: return "the router was not found";
    case 203: case 205: return "the router did not accept the connection";
    case 200: return "the signal was lost (too weak)";
    default: return "";
  }
}
void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) wtReason = info.wifi_sta_disconnected.reason;
}

String jsonEscape(const char* in) {
  String out;
  for (const char* p = in; *p; p++) {
    char c = *p;
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if (c == '\n')        { out += "\\n"; }
    else if ((uint8_t)c < 0x20){ out += ' '; }
    else                       { out += c; }
  }
  return out;
}

// true for a plain whole number like 3900 or -5 (so that text typed by mistake is rejected, not read as 0)
bool isIntString(const String& t) {
  if (t.length() == 0 || t.length() > 6) return false;
  for (unsigned i = 0; i < t.length(); i++) {
    char c = t[i];
    bool digit = (c >= '0' && c <= '9');
    bool sign = (i == 0 && c == '-' && t.length() > 1);
    if (!digit && !sign) return false;
  }
  return true;
}

void setupTouch() { setupLastActivity = millis(); }

// Which actions on the bike confirm a change. Before setup, the knob also does until a button press shows one is fitted.
bool confirmByKnob() { return !knobHasButton || (!bikeSetUp && !buttonSeen); }

// How many of the requested clicks have been made (before setup: either direction, as the knob's direction is unknown)
int pendingProgress() {
  if (!pendingActive || !confirmByKnob()) return 0;
  int got = confirmDir * ENC_DIRECTION * (int)(currentDetent() - pendingBaseDetent);
  if (!bikeSetUp) got = abs(got);
  if (got < 0) got = 0;
  if (got > confirmClicks) got = confirmClicks;
  return got;
}

// Something now waits for the user to confirm at the bike
void beginPending(int kind) {
  pendingKind = kind;
  pendingActive = true;
  pendingUntil = millis() + SETUP_CONFIRM_MS;
  lastResult = "";
  lastResultOk = true;
  confirmDir = (random(2) == 0) ? 1 : -1;
  confirmClicks = (int)random(CONFIRM_CLICKS_MIN, CONFIRM_CLICKS_MAX + 1);
  pendingBaseDetent = currentDetent();      // only turns made from now on count
}

String confirmInstruction() {
  if (!bikeSetUp) return String("Now press the button on the bike to confirm. No button? Turn the knob ") + String(confirmClicks) + " clicks.";
  if (knobHasButton) return String("Now press the button on the bike to confirm.");
  return String("Now turn the knob on the bike ") + String(confirmClicks) + " clicks to the "
         + (confirmDir > 0 ? "right (clockwise)" : "left (counter-clockwise)") + " to confirm.";
}

// One fixed buffer for the bigger answers (settings list, live values, log). With Wi-Fi and Bluetooth both running there
// are only about 14 kB free, in small blocks: a String that has to grow then silently loses text, and the page got half an
// answer. The handlers run one at a time, so they can share it.
char webBuf[2049];
struct WebText {                                       // collects text in webBuf
  enum Mode { FILL, COUNT, SEND } mode;                // FILL: keep it (up to 2048), COUNT: only the length, SEND: send whenever the buffer is full
  size_t used = 0, total = 0;
  explicit WebText(Mode m) : mode(m) {}
  void add(char c) {
    total++;
    if (mode == COUNT) return;
    if (used == sizeof(webBuf) - 1) { if (mode == FILL) return; flush(); }
    webBuf[used++] = c;
  }
  void flush() { if (used) webServer.sendContent(webBuf, used); used = 0; }
  WebText& operator<<(const char* s) { while (*s) add(*s++); return *this; }
  WebText& operator<<(const String& s) { return *this << s.c_str(); }
  WebText& esc(const char* s) {                        // the same rules as jsonEscape()
    for (; *s; s++) {
      if (*s == '"' || *s == '\\') { add('\\'); add(*s); }
      else if (*s == '\n') { add('\\'); add('n'); }
      else add((uint8_t)*s < 0x20 ? ' ' : *s);
    }
    return *this;
  }
};
// Send the first n bytes of webBuf as a complete answer
void sendWebBuf(const char* type, size_t n) {
  webServer.setContentLength(n);
  webServer.send(200, type, "");
  if (n) webServer.sendContent(webBuf, n);
}
void sendJson(int code, const String& body) { webServer.send(code, "application/json", body); }
void sendError(const String& message) {
  sendJson(400, String("{\"ok\":false,\"message\":\"") + jsonEscape(message.c_str()) + "\"}");
}

// ---------------------------------------------------------------------
// The saved home Wi-Fi (flash)
// ---------------------------------------------------------------------
void loadWifiCreds() {
  prefs.begin("bikecfg", true);
  wifiSsid = prefs.getString("wSsid", "");
  wifiPass = prefs.getString("wPass", "");
  wifiDisabled = prefs.getInt("noWifi", 0) != 0;
  prefs.end();
}

void saveWifiCreds(const String& ssid, const String& pass) {
  prefs.begin("bikecfg", false);
  prefs.putString("wSsid", ssid);
  prefs.putString("wPass", pass);
  prefs.remove("noWifi");                    // the owner wants Wi-Fi after all
  prefs.end();
  wifiSsid = ssid;
  wifiPass = pass;
  wifiDisabled = false;
}

void clearWifiCreds(bool bluetoothOnly) {
  prefs.begin("bikecfg", false);
  prefs.remove("wSsid");
  prefs.remove("wPass");
  if (bluetoothOnly) prefs.putInt("noWifi", 1);
  prefs.end();
  wifiSsid = "";
  wifiPass = "";
  if (bluetoothOnly) wifiDisabled = true;
}

// read a one-shot flag from flash and clear it
bool takeFlag(const char* key) {
  prefs.begin("bikecfg", false);
  int v = prefs.getInt(key, 0);
  if (v) prefs.remove(key);
  prefs.end();
  return v != 0;
}

void setFlag(const char* key) {
  prefs.begin("bikecfg", false);
  prefs.putInt(key, 1);
  prefs.end();
}

// ---------------------------------------------------------------------
// Handlers used in both modes
// ---------------------------------------------------------------------
void handlePing() {
  setupTouch();
  webServer.send(200, "text/plain", "ok - the bike is reachable");
}

void handleExit() {
  setupTouch();
  restartAt = millis() + 1500;               // let this reply reach the phone first
  sendJson(200, "{\"ok\":true}");
}

// Optional password for the normal-mode page (WEB_PAGE_PASSWORD). The setup network has its own password.
bool webAuth() {
  if (webPassword.length() == 0) return true;
  if (webServer.authenticate("bike", webPassword.c_str())) return true;
  webServer.requestAuthentication();
  return false;
}

void addGuardedRoute(const char* uri, HTTPMethod method, void (*handler)()) {
  webServer.on(uri, method, [handler]() { if (webAuth()) handler(); });
}

// ---------------------------------------------------------------------
// SETUP mode: only the home Wi-Fi
// ---------------------------------------------------------------------
void handleSetupRoot() {
  setupTouch();
  BikeLog.printf("Setup: the setup page was opened (running for %lu s, free memory %lu bytes)\n",
                (unsigned long)(millis() / 1000), (unsigned long)ESP.getFreeHeap());
  webServer.send(200, "text/html; charset=utf-8", SETUP_PAGE);
}

void handleRedirect() {          // phones probe a few web addresses to decide whether to open the page by itself
  setupTouch();                  // a phone talking to the bike counts as activity
  static uint32_t lastLog = 0;
  if (millis() - lastLog > 3000) {
    lastLog = millis();
    BikeLog.printf("Setup: a phone asked for %s, sending it to the setup page\n", webServer.uri().c_str());
  }
  webServer.sendHeader("Location", "http://192.168.4.1/", true);
  webServer.send(302, "text/plain", "");
}

void handleWifiStatus() {
  setupTouch();
  const char* st = (wtState == WT_CONNECTING) ? "connecting" : (wtState == WT_OK) ? "ok" : (wtState == WT_FAIL) ? "fail" : "idle";
  String j = String("{\"state\":\"") + st + "\""
           + ",\"ssid\":\"" + jsonEscape(wtSsid.c_str()) + "\""
           + ",\"ip\":\"" + jsonEscape(wtIp.c_str()) + "\""
           + ",\"msg\":\"" + jsonEscape(wtMsg.c_str()) + "\""
           + ",\"saved\":" + (wifiSsid.length() ? "true" : "false")
           + ",\"savedSsid\":\"" + jsonEscape(wifiSsid.c_str()) + "\""
           + ",\"auto\":" + (autoSetup ? "true" : "false")
           + ",\"why\":\"" + jsonEscape(setupWhy.c_str()) + "\"}";
  sendJson(200, j);
}

// The setup network pauses while the radio searches the other channels. So there is one search at a time, its result
// is kept, and asking again during a search (or just after one) does not start another.
void wifiScanRequest() {
  if (scanWanted || scanRunning) return;
  scanWanted = true;
  scanAskedAt = millis();
}

// Called every pass of the setup loop: starts a wanted search and collects its result
void wifiScanStep(uint32_t now) {
  if (scanWanted && wtState != WT_CONNECTING && (int32_t)(now - scanAskedAt) >= 200) {
    scanWanted = false;
    scanRunning = (WiFi.scanNetworks(true, false, false, 120) == WIFI_SCAN_RUNNING);   // at most 120 ms per channel (normally 300)
    if (!scanRunning) BikeLog.println("Setup: the search for networks could not start.");
    return;
  }
  if (!scanRunning) return;
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return;
  scanRunning = false;
  if (n < 0) { BikeLog.println("Setup: the search for networks failed."); return; }
  String j = "[";
  int shown = 0;
  for (int i = 0; i < n && shown < 12; i++) {          // results come strongest first; show each name once
    String name = WiFi.SSID(i);
    if (name.length() == 0) continue;
    bool dup = false;
    for (int k = 0; k < i; k++) if (WiFi.SSID(k) == name) { dup = true; break; }
    if (dup) continue;
    if (shown) j += ",";
    j += String("{\"ssid\":\"") + jsonEscape(name.c_str()) + "\",\"rssi\":" + String(WiFi.RSSI(i))
       + ",\"open\":" + (WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
    shown++;
  }
  WiFi.scanDelete();
  scanNets = j + "]";
  scanReady = true;
  scanDoneAt = now;
  BikeLog.printf("Setup: found %d networks in %lu ms\n", shown, (unsigned long)(now - scanAskedAt));
}

// ?start=1 asks for a new search; without it the page gets the last result, or hears that a search is running
void handleWifiScan() {
  setupTouch();
  if (webServer.arg("start") == "1" && !(scanReady && millis() - scanDoneAt < 3000)) wifiScanRequest();
  if (scanWanted || scanRunning) { sendJson(200, "{\"scanning\":true}"); return; }
  sendJson(200, String("{\"scanning\":false,\"ready\":") + (scanReady ? "true" : "false") + ",\"nets\":" + (scanReady ? scanNets : String("[]")) + "}");
}

void handleWifiConnect() {
  setupTouch();
  String ssid = webServer.arg("ssid");
  String pass = webServer.arg("pass");
  if (ssid.length() < 1 || ssid.length() > 32) { sendError("Please enter the network name (1 to 32 characters)."); return; }
  if (pass.length() != 0 && (pass.length() < 8 || pass.length() > 63)) {
    sendError("A Wi-Fi password has 8 to 63 characters. Leave it empty only for a network without a password.");
    return;
  }
  if (wtState == WT_CONNECTING) { sendError("The bike is still trying the previous network. Please wait a moment."); return; }
  if (scanRunning) { sendError("The bike is still searching for networks. Please try again in a few seconds."); return; }
  scanWanted = false;
  wtSsid = ssid;
  wtPass = pass;
  wtMsg = "";
  wtIp = "";
  wtState = WT_CONNECTING;
  wtStarted = millis();
  wtReason = 0;
  wtRetried = false;
  BikeLog.printf("Setup: trying the Wi-Fi network '%s' ...\n", ssid.c_str());
  WiFi.scanDelete();                                   // a finished scan must not be left in the radio's way
  WiFi.disconnect(false, false);
  delay(100);
  WiFi.begin(ssid.c_str(), pass.c_str());
  sendJson(200, "{\"ok\":true}");
}

// Called every pass of the setup loop: watches the connection attempt
void wifiTestStep(uint32_t now) {
  if (wtState != WT_CONNECTING) return;
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    saveWifiCreds(wtSsid, wtPass);
    wtIp = WiFi.localIP().toString();
    wtState = WT_OK;
    BikeLog.printf("Setup: connected to '%s', address %s. The Wi-Fi details are saved.\n", wtSsid.c_str(), wtIp.c_str());
    return;
  }
  uint32_t waited = now - wtStarted;
  if (waited > 9000 && !wtRetried) {                   // nothing after 9 s: start the attempt again once, cleanly
    wtRetried = true;
    BikeLog.printf("Setup: no answer yet (status %d, driver reason %d), trying once more.\n", (int)st, (int)wtReason);
    WiFi.disconnect(false, false);
    delay(100);
    WiFi.begin(wtSsid.c_str(), wtPass.c_str());
    return;
  }
  bool failedFast = (waited > 6000) && (st == WL_NO_SSID_AVAIL || st == WL_CONNECT_FAILED);
  if (failedFast || waited > WIFI_CONNECT_TIMEOUT_MS) {
    if (st == WL_NO_SSID_AVAIL)
      wtMsg = String("The bike cannot see a network called '") + wtSsid + "'. Check the spelling (capital letters matter), that it is a 2.4 GHz network, and that the bike is not too far from the router.";
    else if (st == WL_CONNECT_FAILED)
      wtMsg = String("The bike found '") + wtSsid + "' but it did not accept the connection. Check the password.";
    else
      wtMsg = String("The bike could not join '") + wtSsid + "' within 20 seconds. Check the name and password, and move the bike closer to the router.";
    if (wifiReasonText(wtReason)[0]) wtMsg += String(" (The Wi-Fi driver says: ") + wifiReasonText(wtReason) + ".)";
    BikeLog.printf("Setup: join failed, status %d, driver reason %d\n", (int)st, (int)wtReason);
    wtState = WT_FAIL;
    WiFi.disconnect(false, false);                     // stop trying: retries would keep switching the radio channel and upset this page
    BikeLog.printf("Setup: could not join '%s' (%s)\n", wtSsid.c_str(), wtMsg.c_str());
  }
}

void handleWifiForget() {
  setupTouch();
  clearWifiCreds(false);
  wtState = WT_IDLE;
  BikeLog.println("Setup: the saved Wi-Fi was forgotten.");
  sendJson(200, "{\"ok\":true}");
}

// "Ride now" (forever = 0: one start without waiting) or "Bluetooth only" (forever = 1: forget Wi-Fi, stop asking)
void handleWifiSkip() {
  setupTouch();
  if (webServer.arg("forever") == "1") {
    clearWifiCreds(true);
    BikeLog.println("Setup: Bluetooth only. The saved Wi-Fi was forgotten and setup will not open by itself again.");
  } else {
    setFlag("wifiSkip");
    BikeLog.println("Setup: riding now. The Wi-Fi is tried in the background.");
  }
  restartAt = millis() + 1500;
  sendJson(200, "{\"ok\":true}");
}

// ---------------------------------------------------------------------
// NORMAL mode: the full page
// ---------------------------------------------------------------------
// Send a big page straight from flash in small pieces. webServer.send(code, type, page) first copies the whole page into
// one block of RAM, which can fail when memory is tight (Wi-Fi + Bluetooth leave little): the browser then got a blank page.
void sendPageInPieces(const char* page) {
  size_t total = strlen(page);
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.setContentLength(total);
  webServer.send(200, "text/html; charset=utf-8", "");
  for (size_t at = 0; at < total; at += 1024) {
    size_t n = total - at; if (n > 1024) n = 1024;
    webServer.sendContent(page + at, n);
  }
}

void handleBikeRoot() {
  setupTouch();
  BikeLog.printf("Web: the page was opened by %s (free memory %lu bytes, largest block %lu)\n",
                webServer.client().remoteIP().toString().c_str(), (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  sendPageInPieces(BIKE_PAGE);
}

void handleSchema() {
  setupTouch();
  size_t length = 0;
  for (int pass = 0; pass < 2; pass++) {               // first count the length, then send
    WebText j(pass == 0 ? WebText::COUNT : WebText::SEND);
    if (pass == 1) {
      webServer.setContentLength(length);
      webServer.send(200, "application/json", "");
    }
    j << "[";
    for (int i = 0; i < N_SETTINGS; i++) {
      const SettingDef& s = SETTINGS[i];
      if (i) j << ",";
      (j << "{\"key\":\"").esc(s.key) << "\",\"label\":\"";
      j.esc(s.label) << "\",\"help\":\"";
      j.esc(s.help) << "\",\"unit\":\"";
      j.esc(s.unit) << "\",\"min\":" << String(s.minV) << ",\"max\":" << String(s.maxV)
        << ",\"value\":" << String(*s.value) << ",\"default\":" << String(s.defaultV)
        << ",\"group\":" << String((int)s.group) << "}";
    }
    j << "]";
    length = j.total;
    if (pass == 1) j.flush();
  }
}

void expirePendingIfDue() {
  if (pendingActive && (int32_t)(millis() - pendingUntil) >= 0) {
    pendingActive = false;
    lastResult = "It was not confirmed at the bike in time, so nothing was changed.";
    lastResultOk = false;
  }
}

extern uint32_t recalAt;
extern EditMode tuneEnd;
void recalCancel(const char* where);
// While a confirmed recalibration counts down, nothing else may be started from the page
bool refusedForRecal() {
  if (!recalWaiting) return false;
  sendError("The bike is about to recalibrate. Wait until it is done, or cancel it first.");
  return true;
}

extern int wizLight, wizHeavy, wizKnob, wizPulses;
extern long wizPulseBase;

void handleState() {
  setupTouch();
  expirePendingIfDue();
  uint32_t now = millis();
  int secs = pendingActive ? (int)((pendingUntil - now) / 1000) + 1 : 0;
  int pot = readPot();
  float cadence = cadenceFromSpeed(speedMs);
  float level = calibrated ? potToLevel((float)pot) : -1.0f;
  int power = -1;
  int ble = -1;
#if ENABLE_BLE_FTMS
  ble = bleConnected ? 1 : 0;
  if (bleReportPower) power = estimatePowerW(cadence, level < 0 ? 0 : level);
#endif
  WebText j(WebText::FILL);
  j << "{\"pot\":" << String(pot)
    << ",\"pending\":" << (pendingActive ? "true" : "false")
    << ",\"secs\":" << String(secs)
    << ",\"kind\":\"" << (pendingKind == PEND_RECAL ? "recal" : pendingKind == PEND_SETUP ? "setup" : pendingKind == PEND_RESET ? "reset" : pendingKind == PEND_OPTS ? "opts" : pendingKind == PEND_TUNE ? "tune" : "limits") << "\""
    << ",\"wiz\":{\"on\":" << (wizardActive ? "true" : "false") << ",\"light\":" << String(wizLight) << ",\"heavy\":" << String(wizHeavy)
    << ",\"knob\":" << String(wizKnob) << ",\"pulses\":" << String(wizPulses) << ",\"counting\":" << (wizPulseBase >= 0 ? "true" : "false")
    << ",\"dist\":" << String(distPerTurnCm) << "}"
    << ",\"how\":\"" << (!bikeSetUp ? "either" : knobHasButton ? "button" : "knob") << "\""
    << ",\"opt\":{\"ctrl\":" << String(controlMode) << ",\"pwr\":" << String(motorPowerPct) << ",\"minUp\":" << String(MIN_PWM_UP) << ",\"minDn\":" << String(MIN_PWM_DOWN)
    << ",\"tauUp\":" << String((int)(BRAKE_TAU_UP * 1000.0f + 0.5f)) << ",\"tauDn\":" << String((int)(BRAKE_TAU_DOWN * 1000.0f + 0.5f))
    << ",\"btn\":" << String(knobHasButton ? 1 : 0) << ",\"seen\":" << (buttonSeen ? "true" : "false")
    << ",\"webPw\":" << (webPassword.length() ? "true" : "false") << ",\"apDef\":" << (apPassword == SETUP_AP_PASSWORD ? "true" : "false") << "}"
    << ",\"dir\":\"" << (confirmDir > 0 ? "right (clockwise)" : "left (counter-clockwise)") << "\""
    << ",\"clicks\":" << String(confirmClicks)
    << ",\"got\":" << String(pendingProgress())
    << ",\"result\":\"" << jsonEscape(lastResult.c_str()) << "\""
    << ",\"ok\":" << (lastResultOk ? "true" : "false")
    << ",\"calReport\":\"" << jsonEscape(calReportText.c_str()) << "\""
    << ",\"calOk\":" << (calReportOk ? "true" : "false")
    << ",\"calibrated\":" << (calibrated ? "true" : "false")
    << ",\"calIn\":" << String(recalWaiting ? (int)((recalAt - now + 999) / 1000) : -1)
    << ",\"tune\":" << String(!tuneMode ? 0 : editMode == EDIT_LOW ? 1 : 2)
    << ",\"tuned\":" << String(tunedEnds)
    << ",\"tuneEnd\":" << (tuneEnd == EDIT_LOW ? "\"low\"" : "\"high\"")
    << ",\"rises\":" << (RESISTANCE_RISES_WITH_POT ? "true" : "false")
    << ",\"lim\":[" << String(potMin) << "," << String(potMax) << "],\"hard\":[" << String(limitLowStop()) << "," << String(limitHighStop()) << "]"
    << ",\"cal\":[" << String(calMin) << "," << String(calMax) << "]"
    << ",\"kmh\":" << String(speedMs * 3.6f, 1)
    << ",\"cad\":" << String(cadence, 0)
    << ",\"level\":" << String(level, 0)
    << ",\"target\":" << String(target, 0)
    << ",\"pwr\":" << String(power)
    << ",\"ble\":" << String(ble)
    << ",\"fault\":" << (fault ? "true" : "false")
    << ",\"faultHint\":\"" << String(CLEAR_FAULT_HINT) << "\""
#if ENABLE_BLE_FTMS
    << ",\"grade\":{\"on\":" << (gradeActive && knobOnGrade ? "true" : "false") << ",\"app\":" << String((int)lroundf(gradeLevelPct))
    << ",\"knob\":" << String((int)lroundf(knobOffsetPct)) << "}"
#endif
    << ",\"rssi\":" << String(WiFi.RSSI())
    << ",\"up\":" << String((unsigned long)(now / 1000))
    << ",\"heap\":" << String((unsigned long)ESP.getFreeHeap())
    << ",\"ip\":\"" << WiFi.localIP().toString() << "\""
    << ",\"fw\":\"" << FIRMWARE_TAG << "\"}";
  sendWebBuf("application/json", j.used);
}

// ---- Fine tune: the owner sets one end of the range by moving the motor there ----
// The end is chosen on the page and the start is confirmed at the bike. The motor goes to that end; the page buttons or the knob
// move it. A press of the button on the bike saves it. The other end stays as it is.
const uint32_t TUNE_IDLE_MS = 600000;

EditMode tuneEnd = EDIT_LOW;              // the end that was chosen on the page

void tuneStart() {
  if (!calibrated || fault) {
    lastResult = "Fine tune needs a calibrated bike without a fault. Recalibrate first.";
    lastResultOk = false;
    return;
  }
  if (editMode != EDIT_NONE) editCancel();
  lastResult = "";
  tuneBackTo = target;
  tuneLastUse = millis();
  tuneMode = true;
  backupMin = potMin;
  backupMax = potMax;
  editMode = tuneEnd;
  holding = false;
  target = (float)(tuneEnd == EDIT_LOW ? potMin : potMax);
  BikeLog.printf("FINE TUNE %s END (now %.0f, hard limits %d..%d). The page buttons or the knob move the motor.\n  A press of the button saves this end.\n",
                 tuneEnd == EDIT_LOW ? "LOW" : "HIGH", target, editLowest(), editHighest());
}

// Called when the edit ends, by the page, the button, a fault or the time limit
void tuneEnded(bool saved) {
  const bool low = (editMode == EDIT_LOW);               // (only used when it was saved)
  editMode = EDIT_NONE;
  tuneMode = false;
  target = constrain(tuneBackTo, (float)potMin, (float)potMax);
  holding = false;
  if (saved) {
    storeCalReport(true, String(low ? "Low" : "High") + " end fine-tuned by hand. The bike can now move between " + String(calMin) + " and " + String(calMax) + ".");
    lastResult = String("The ") + (low ? "low" : "high") + " end is saved. The bike now moves between " + String(calMin) + " and " + String(calMax) + ".";
  } else lastResult = "Fine tune was cancelled. Nothing was changed.";
  lastResultOk = saved;
}

void tuneFault() {
  lastResult = "The motor could not move there, perhaps because the mechanism is at its end. Fine tune has stopped and nothing was changed.";
  lastResultOk = false;
}

void handleTune() {
  setupTouch();
  if (refusedForRecal()) return;
  const String a = webServer.arg("action");
  if (a == "start") {
    if (wizardActive) { sendError("Setup is running. Finish or cancel it first."); return; }
    if (editMode != EDIT_NONE) { sendError("The limits are being edited at the bike right now. Finish or cancel that first."); return; }
    if (!calibrated) { sendError("The bike is not calibrated yet. Recalibrate first."); return; }
    if (fault) { sendError("The motor has been stopped because of a problem. Clear that first."); return; }
    const String end = webServer.arg("end");
    if (end != "low" && end != "high") { sendError("Choose the low end or the high end."); return; }
    tuneEnd = (end == "low") ? EDIT_LOW : EDIT_HIGH;
    beginPending(PEND_TUNE);
    sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
    return;
  }
  if (!tuneMode) { sendError("Fine tune is not running."); return; }
  tuneLastUse = millis();
  const int heavier = RESISTANCE_RISES_WITH_POT ? 1 : -1;
  if (a == "a" || a == "b" || a == "A" || a == "B") {              // lighter: a/A, heavier: b/B, capital = big step
    const int step = (a == "A" || a == "B") ? TUNE_BIG_STEP : TUNE_STEP;
    if (!moveLimit((a == "b" || a == "B") ? step * heavier : -step * heavier)) {
      sendError("It cannot go further: this is the hard limit (see Safety limits), or the two ends would be too close together.");
      return;
    }
  } else if (a == "save") {
    editAdvance();
  } else if (a == "cancel") {
    editCancel();
  } else { sendError("Unknown request."); return; }
  sendJson(200, "{\"ok\":true}");
}

// The page sends the new values; they are checked and then WAIT for the button on the bike.
void handleStage() {
  setupTouch();
  if (refusedForRecal()) return;
  if (editMode != EDIT_NONE) { sendError("The limits are being edited at the bike right now. Finish or cancel that first."); return; }
  if (webServer.hasArg("action") && webServer.arg("action") == "recal") {     // a recalibration request
    int power = 0;                                     // the page asks for the motor power first: too little and nothing moves
    if (webServer.hasArg("pwr")) {
      const String p = webServer.arg("pwr");
      power = isIntString(p) ? p.toInt() : 0;
      if (power < 30 || power > 100) { sendError("Motor power must be 30 to 100 percent."); return; }
    }
    recalPower = power;
    recalKeep = webServer.arg("keep") != "0";          // "0": find the ends again instead of keeping the fine-tuned ones
    beginPending(PEND_RECAL);
    BikeLog.println("Web: a recalibration is waiting for confirmation at the bike.");
    sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
    return;
  }
  int v[N_SETTINGS];
  for (int i = 0; i < N_SETTINGS; i++) v[i] = *SETTINGS[i].value;      // settings of the other group keep their current values
  for (int i = 0; i < N_SETTINGS; i++) {
    if (SETTINGS[i].group != GROUP_LIMITS) continue;
    if (!webServer.hasArg(SETTINGS[i].key) || !isIntString(webServer.arg(SETTINGS[i].key))) {
      lastResult = "Please enter a whole number in every box.";
      lastResultOk = false;
      pendingActive = false;
      sendError(lastResult);
      return;
    }
    v[i] = webServer.arg(SETTINGS[i].key).toInt();
  }
  const char* why = validateSettings(v);
  if (why) {
    lastResult = why;
    lastResultOk = false;
    pendingActive = false;
    sendError(lastResult);
    return;
  }
  bool same = true;
  for (int i = 0; i < N_SETTINGS; i++) if (SETTINGS[i].group == GROUP_LIMITS && v[i] != *SETTINGS[i].value) same = false;
  if (same) {
    lastResult = "Those are the values already in use, so there is nothing to change.";
    lastResultOk = false;
    pendingActive = false;
    sendError(lastResult);
    return;
  }
  for (int i = 0; i < N_SETTINGS; i++) pendingVals[i] = v[i];
  beginPending(PEND_LIMITS);
  BikeLog.println("Web: a change of the safety limits is waiting for confirmation at the bike.");
  sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
}

// The "Apps and Bluetooth" settings: checked and saved at once (they do not affect safety, so no confirmation at the bike).
#if ENABLE_BLE_FTMS
// "Make this my normal": the knob difference of this app ride becomes part of every app ride
void handleMakeNormal() {
  setupTouch();
  if (!gradeMakeNormal()) {
    sendError("There is no knob difference to save right now. It needs an app that is sending the hills, and a turn of the knob.");
    return;
  }
  pendingVals[SET_GRADE_ADJ] = gradeAdjust;            // a safety change waiting for its confirmation must not undo this
  saveSettings();
  lastResult = String("Saved: your normal for app hills is now ") + (gradeAdjust > 0 ? "+" : "") + String(gradeAdjust) + " percent. The resistance stays as it is.";
  lastResultOk = true;
  BikeLog.printf("Web: normal for app hills saved: %+d%%\n", gradeAdjust);
  sendJson(200, String("{\"ok\":true,\"value\":") + String(gradeAdjust) + ",\"message\":\"" + jsonEscape(lastResult.c_str()) + "\"}");
}
#endif

void handleSaveApps() {
  setupTouch();
  int v[N_SETTINGS];
  for (int i = 0; i < N_SETTINGS; i++) v[i] = *SETTINGS[i].value;
  for (int i = 0; i < N_SETTINGS; i++) {
    if (SETTINGS[i].group != GROUP_APPS) continue;
    if (!webServer.hasArg(SETTINGS[i].key) || !isIntString(webServer.arg(SETTINGS[i].key))) {
      lastResult = "Please enter a whole number in every box.";
      lastResultOk = false;
      sendError(lastResult);
      return;
    }
    v[i] = webServer.arg(SETTINGS[i].key).toInt();
  }
  const char* why = validateSettings(v);
  if (why) {
    lastResult = why;
    lastResultOk = false;
    sendError(lastResult);
    return;
  }
  bool same = true;
  for (int i = 0; i < N_SETTINGS; i++) if (SETTINGS[i].group == GROUP_APPS && v[i] != *SETTINGS[i].value) same = false;
  if (same) {
    lastResult = "Those are the values already in use, so there is nothing to change.";
    lastResultOk = false;
    sendError(lastResult);
    return;
  }
  for (int i = 0; i < N_SETTINGS; i++) if (SETTINGS[i].group == GROUP_APPS) *SETTINGS[i].value = v[i];
  saveSettings();
  lastResult = "Saved. The data sent to apps changes at once. The advertised features and resistance range are picked up when an app next connects to a freshly started bike.";
  lastResultOk = true;
  BikeLog.println("Web: app settings saved.");
  sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(lastResult.c_str()) + "\"}");
}

void handleCancel() {
  setupTouch();
  if (webServer.hasArg("seen")) {                      // OK was pressed on a message: do not show it again
    lastResult = "";
    sendJson(200, "{\"ok\":true}");
    return;
  }
  if (recalWaiting) recalCancel("on the web page");
  if (pendingActive) {
    pendingActive = false;
    lastResult = "Cancelled. Nothing was changed.";
    lastResultOk = true;
  }
  sendJson(200, "{\"ok\":true}");
}

// The log. The page asks for the part after the position it already has; the answer is plain text with the new
// position in the X-Next header (X-More: there is more waiting, X-Gap: some output was missed or the bike restarted).
// ---------------------------------------------------------------------
// Commands typed on the web page: the same ones as the serial monitor.
// The page only QUEUES the command; loop() runs it (like a serial command), so a long command never sits inside a web request.
// Changing the safety limits and recalibrating stay behind the confirmation at the bike.
// ---------------------------------------------------------------------
String   webCmdQueued;
bool     webCmdWaiting = false;

bool webCmdAllowed(const String& c, String* why) {
  // Only exact, known commands. The serial handler looks at the first letter only ("calibrate" would start a calibration,
  // "edit" the limit editor), so anything unknown is refused here instead of being passed on.
  static const char* const exact[] = { "help", "?", "m", "l", "h", "s", "v", "x", "trip", "ble", "limits", "lag", "lagreset",
                                       "wifi", "wifi on", "wifi off", "wififorget", "setup", "host on", "host off", nullptr };
  for (int i = 0; exact[i]; i++) if (c == exact[i]) return true;
  if (c == "c") return true;                                                 // handled in handleCmd: only after confirmation at the bike
  bool digitsOnly = c.length() > 1;                                          // +N / -N clicks, tNNNN, res N
  char f = c[0];
  if (f == '+' || f == '-' || f == 't') {
    for (size_t i = 1; i < c.length(); i++) if (!isDigit(c[i])) digitsOnly = false;
    if (digitsOnly) return true;
  }
  if (c.startsWith("res ")) {
    bool ok = c.length() > 4;
    for (size_t i = 4; i < c.length(); i++) if (!isDigit(c[i])) ok = false;
    if (ok) return true;
  }
  if (c == "e" || c.startsWith("setmin") || c.startsWith("setmax") || c == "limitsreset") {
    *why = "Safety limits are changed with the boxes above (they are confirmed at the bike), not with this command.";
  } else if (f == 'd' || f == 'p' || c.startsWith("calib")) {
    *why = "That test runs on the serial monitor only (it blocks the bike for a while or drives the motor).";
  } else {
    *why = "Not a command the web page accepts. Type help for the list.";
  }
  return false;
}

void handleCmd() {
  setupTouch();
  if (refusedForRecal()) return;
  String line = webServer.arg("line");
  line.trim();
  if (line.length() == 0 || line.length() > 32) { sendError("Please type a command (up to 32 characters)."); return; }
  for (size_t i = 0; i < line.length(); i++) if (line[i] < 32 || line[i] > 126) { sendError("That command has characters the bike does not understand."); return; }
  String why;
  if (!webCmdAllowed(line, &why)) { sendError(why); return; }
  if (webCmdWaiting) { sendError("The bike is still busy with the previous command. Try again in a moment."); return; }
  if (line == "c") {                                    // recalibration: only after confirmation at the bike
    if (editMode != EDIT_NONE) { sendError("The limits are being edited at the bike right now. Finish or cancel that first."); return; }
    recalPower = 0;
    recalKeep = true;
    beginPending(PEND_RECAL);
    BikeLog.println("Web: a recalibration is waiting for confirmation at the bike.");
    sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
    return;
  }
  webCmdQueued = line;
  webCmdWaiting = true;
  sendJson(200, "{\"ok\":true}");
}

void handleCommand(String cmd);                         // defined further down (the serial command handler)

// Called from loop(), next to the serial commands
void runWebCommand() {
  if (!webCmdWaiting) return;
  webCmdWaiting = false;
  BikeLog.printf("> %s   (from the web page)\n", webCmdQueued.c_str());
  handleCommand(webCmdQueued);
}

// ---------------------------------------------------------------------
// First-time setup wizard. Works on any bike: the owner nudges the motor to the lightest and the heaviest position and saves
// each; the motor direction, the knob direction and the speed sensor are worked out on the way. The motor only moves in
// short bursts that END BEFORE the page gets its answer, and starting the wizard is confirmed at the bike.
// ---------------------------------------------------------------------
int      wizLight = -1, wizHeavy = -1;     // saved pot positions (-1 = not saved yet)
int      wizKnob = 0;                      // +1 / -1 once the knob has been checked
int      wizPulses = 0;                    // pulses counted in the 10 pedal turns (0 = not done)
long     wizPulseBase = -1;                // counting in progress from this pulse number
int32_t  wizKnobBase = 0;
int      wizOldPolarity = 1;
uint32_t wizLastUse = 0;
extern const uint32_t WIZ_IDLE_MS = 600000;       // an abandoned wizard ends itself
const int      WIZ_STEP_SMALL_MS = 180, WIZ_STEP_BIG_MS = 500;

int32_t   wizMoveBase = 0;                  // knob position already acted on
const int WIZ_KNOB_COUNTS = 15;             // one click: drive until the sensor has moved this far (it coasts a little on)

// Called from loop(), so it never overlaps a web request: the burst is over before the page is served again
void wizardKnobStep() {
  const int32_t d = currentDetent();
  if (!wizKnob) { wizMoveBase = d; return; }        // until the knob step is done, the knob moves nothing
  const int32_t clicks = (d - wizMoveBase) * wizKnob;
  if (clicks == 0) return;
  wizMoveBase = d;
  wizLastUse = millis();
  const int dir = clicks > 0 ? 1 : -1;              // clockwise raises the reading (= heavier on the standard bike)
  const int want = (int)min((long)abs((int)clicks), 4L) * WIZ_KNOB_COUNTS;
  const int from = readPot();
  if ((dir > 0 && from > 4095 - ADC_GUARD) || (dir < 0 && from < ADC_GUARD)) return;
  const int duty = controlMode == CONTROL_FULLSPEED ? 255 : (dir > 0 ? MIN_PWM_UP : MIN_PWM_DOWN);
  const uint32_t t0 = millis();
  int v = from;
  drive(dir * duty);
  while (millis() - t0 < 1200) {
    delay(2);
    v = readPot();
    if (abs(v - from) >= want) break;
    if ((dir > 0 && v > 4095 - ADC_GUARD) || (dir < 0 && v < ADC_GUARD)) break;
  }
  brake();
  drive(0);
  if ((v - from) * dir <= -15) { POLARITY = -POLARITY; BikeLog.println("Setup wizard: the motor is wired the other way round; noted."); }
  BikeLog.printf("Setup wizard: knob, sensor %d -> %d\n", from, readPot());
}

void wizardStart() {
  stopMotor();
  wizLight = wizHeavy = -1;
  wizKnob = 0;
  wizPulses = 0;
  wizPulseBase = -1; countingPulses = false;
  wizOldPolarity = POLARITY;
  wizKnobBase = wizMoveBase = currentDetent();
  wizLastUse = millis();
  wizardActive = true;
  lastResult = "Setup started. Follow the steps under 'First-time setup', at the bottom of the page.";
  lastResultOk = true;
  BikeLog.println("Setup wizard: started (confirmed at the bike).");
}

void wizardEnd() {
  drive(0);
  wizardActive = false;
  wizPulseBase = -1; countingPulses = false;
  int here = readPot();
  if (calibrated) resetControlState(constrain((float)here, (float)potMin, (float)potMax));
}

void wizardCancel(const char* why) {
  if (!wizardActive) return;
  POLARITY = wizOldPolarity;
  wizardEnd();
  BikeLog.printf("Setup wizard: %s. Nothing was changed.\n", why);
}

// One burst. Returns how far the reading moved.
int wizardNudge(int dir, int ms) {
  int from = readPot();
  uint32_t t0 = millis();
  drive(dir * 255);
  while (millis() - t0 < (uint32_t)ms) {
    delay(5);
    int v = readPot();
    if ((dir > 0 && v > 4095 - ADC_GUARD) || (dir < 0 && v < ADC_GUARD)) break;   // never into the sensor's end
  }
  brake();
  delay(250);
  drive(0);
  return readPot() - from;
}

const char* wizardFinish() {
  if ((wizLight < 0) != (wizHeavy < 0)) return "Save both the lightest and the heaviest position, or neither (to keep the current range).";
  const bool newRange = wizLight >= 0;
  int lo = min(wizLight, wizHeavy), hi = max(wizLight, wizHeavy);
  if (newRange) {
    if (hi - lo < MIN_TRAVEL) return "The two positions are too close together. Move further apart and save them again.";
    int v[N_SETTINGS];
    for (int i = 0; i < N_SETTINGS; i++) v[i] = *SETTINGS[i].value;
    v[SET_HARD_MIN] = lo - allowLow;
    v[SET_HARD_MAX] = hi + allowHigh;
    v[SET_TRAVEL] = 0;
    const char* why = validateSettings(v);
    if (why) return why;
    for (int i = 0; i < N_SETTINGS; i++) *SETTINGS[i].value = v[i];
    saveSettings();
    RESISTANCE_RISES_WITH_POT = wizHeavy > wizLight;
  }
  if (wizKnob) ENC_DIRECTION = wizKnob;
  if (wizPulses) pulsesPer10Turns = wizPulses;
  prefs.begin("bikecfg", false);
  prefs.putInt("motorPol", POLARITY);
  prefs.putInt("knobDir", ENC_DIRECTION);
  prefs.putInt("resRises", RESISTANCE_RISES_WITH_POT ? 1 : 0);
  prefs.putInt("ppr10", pulsesPer10Turns);
  prefs.putInt("distCm", distPerTurnCm);
  prefs.putInt("wizVer", 1);
  prefs.end();
  bikeSetUp = true;
  DIST_PER_PULSE_M = (distPerTurnCm / 100.0f) * 10.0f / pulsesPer10Turns;
  if (newRange) {
    calMin = potMin = lo;
    calMax = potMax = hi;
    tunedEnds = 0;
    saveLimits();
    resetLag();
  }
  calibrated = newRange || loadCalibration();
  fault = false;
  wizardEnd();
  BikeLog.printf("Setup wizard: finished. Range %d..%d, resistance %s with the reading, motor %s, %d pulses per 10 pedal turns.\n",
                 potMin, potMax, RESISTANCE_RISES_WITH_POT ? "rises" : "falls", POLARITY > 0 ? "normal" : "reversed", pulsesPer10Turns);
  return nullptr;
}

// Everything back to a new bike, except what belongs to this bike's surroundings: the Wi-Fi details and the motor power (it
// depends on the motor supply; back at 40 % the motor might not move, and the calibration after the reset would fail).
void factoryReset() {
  prefs.begin("bikecfg", false);
  for (int i = 0; i < N_SETTINGS; i++) prefs.remove(SETTINGS[i].key);
  const char* extra[] = { "motorPol", "knobDir", "resRises", "ppr10", "distCm", "wizVer", "calFresh", "calReq",
                          "ctrl", "knobBtn", "minUp", "minDn", "tauUp", "tauDn", "apPass", "webPass" };
  for (const char* k : extra) prefs.remove(k);
  prefs.end();
  resetLag();
  prefs.begin("motorcal", false);
  prefs.clear();
  prefs.end();
  restartNow("factory reset (the Wi-Fi details and the motor power are kept)");
}

BikeOptions pendingOpts;

bool readInt(const char* name, int lo, int hi, int& out) {
  String v = webServer.arg(name);
  if (v.length() == 0 || v.length() > 4) return false;
  for (size_t i = 0; i < v.length(); i++) if (v[i] < '0' || v[i] > '9') return false;
  out = v.toInt();
  return out >= lo && out <= hi;
}

bool plainText(const String& t) {
  for (size_t i = 0; i < t.length(); i++) if (t[i] < 32 || t[i] > 126) return false;
  return true;
}

// Fills 'o' from the request; returns what is wrong, or nullptr
const char* readOptions(BikeOptions& o) {
  if (!readInt("ctrl", CONTROL_FULLSPEED, CONTROL_PWM, o.ctrl)) return "Choose the control mode.";
  if (!readInt("minUp", 80, 255, o.minUp) || !readInt("minDn", 80, 255, o.minDn)) return "Minimum motor power must be 80 to 255.";
  if (!readInt("pwr", 30, 100, o.pwr)) return "Motor power must be 30 to 100 percent.";
  if (!readInt("tauUp", 0, 600, o.tauUp) || !readInt("tauDn", 0, 600, o.tauDn)) return "Braking must be 0 to 600.";
  if (!readInt("btn", 0, 1, o.btn)) return "Choose whether a button is fitted.";
  // 'yes' must be proven by a press (unless that was done in an earlier setup): without a button nothing could be confirmed
  if (o.btn == 1 && !buttonSeen && !(bikeSetUp && knobHasButton)) return "Press the button on the bike once, then save again. No button? Set 'Push button fitted' to no.";
  o.apPass = webServer.arg("apPass");
  o.webPass = webServer.arg("webPass");
  o.webOff = webServer.arg("webOff") == "1";
  if (o.apPass.length() && (o.apPass.length() < 8 || o.apPass.length() > 63 || !plainText(o.apPass))) return "The setup network password must be 8 to 63 ordinary characters.";
  if (o.webPass.length() > 32 || !plainText(o.webPass)) return "The page password must be at most 32 ordinary characters.";
  return nullptr;
}

void applyOptions(const BikeOptions& o) {
  const bool modeChanged = (o.ctrl != controlMode);
  prefs.begin("bikecfg", false);
  prefs.putInt("ctrl", o.ctrl);
  prefs.putInt("knobBtn", o.btn);
  prefs.putInt("pwr", o.pwr);
  prefs.putInt("minUp", o.minUp);
  prefs.putInt("minDn", o.minDn);
  prefs.putInt("tauUp", o.tauUp);
  prefs.putInt("tauDn", o.tauDn);
  if (o.apPass.length())  prefs.putString("apPass", o.apPass);
  if (o.webOff)           prefs.putString("webPass", "");
  else if (o.webPass.length()) prefs.putString("webPass", o.webPass);
  prefs.end();
  knobHasButton = o.btn != 0;
  motorPowerPct = o.pwr;
  MIN_PWM_UP = o.minUp;
  MIN_PWM_DOWN = o.minDn;
  BRAKE_TAU_UP = o.tauUp / 1000.0f;
  BRAKE_TAU_DOWN = o.tauDn / 1000.0f;
  if (o.apPass.length()) apPassword = o.apPass;
  if (o.webOff) webPassword = "";
  else if (o.webPass.length()) webPassword = o.webPass;
  BikeLog.println("Bike options saved.");
  if (modeChanged) restartAt = millis() + 1500;     // the motor pins are set up differently: restart (controlMode is loaded then)
}

void handleOptions() {
  setupTouch();
  if (refusedForRecal()) return;
  if (wizardActive) { sendError("Setup is running: the options are saved by 'Finish and save'."); return; }
  if (editMode != EDIT_NONE) { sendError("The limits are being edited at the bike right now. Finish or cancel that first."); return; }
  BikeOptions o;
  const char* why = readOptions(o);
  if (why) { sendError(why); return; }
  pendingOpts = o;
  beginPending(PEND_OPTS);
  sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
}

void handleWizard() {
  setupTouch();
  if (refusedForRecal()) return;
  String a = webServer.arg("action");
  String msg;
  if (a == "start" || a == "reset") {
    if (editMode != EDIT_NONE) { sendError("The limits are being edited at the bike right now. Finish or cancel that first."); return; }
    beginPending(a == "start" ? PEND_SETUP : PEND_RESET);
    sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(confirmInstruction().c_str()) + "\"}");
    return;
  }
  if (!wizardActive) { sendError("Setup is not running. Press 'Start setup' first."); return; }
  wizLastUse = millis();
  if (a == "a" || a == "b" || a == "A" || a == "B") {            // small: a/b, big: A/B
    int dir = (a == "a" || a == "A") ? 1 : -1;
    int now_ = readPot();
    if ((dir > 0 && now_ > 4095 - ADC_GUARD) || (dir < 0 && now_ < ADC_GUARD)) { sendError("The sensor is at its end. Move the other way, or reposition the sensor on its shaft."); return; }
    int moved = wizardNudge(dir, (a == "A" || a == "B") ? WIZ_STEP_BIG_MS : WIZ_STEP_SMALL_MS);
    BikeLog.printf("Setup wizard: nudge %s, sensor %d -> %d\n", dir > 0 ? "A" : "B", now_, now_ + moved);
    if (abs(moved) < 15) { sendError("The sensor did not move. Try a big step. If it still does not, check the motor power and wiring."); return; }
    if (moved * dir < 0) { POLARITY = -POLARITY; BikeLog.println("Setup wizard: the motor is wired the other way round; noted."); }
  } else if (a == "light" || a == "heavy") {
    int v = readPot();
    if (v < allowLow + ADC_GUARD || v > 4095 - ADC_GUARD - allowHigh) { sendError("This is too close to the sensor's own end. Reposition the sensor on its shaft so both positions are well inside its range."); return; }
    (a == "light" ? wizLight : wizHeavy) = v;
    msg = "Saved.";
  } else if (a == "knobstart") {
    wizKnobBase = currentDetent(); wizKnob = 0; msg = "Turn the knob clockwise a few clicks, then press 'I turned it'.";
  } else if (a == "knobdone") {
    int32_t d = currentDetent() - wizKnobBase;
    if (d == 0) { sendError("The knob did not register. Turn it a few more clicks clockwise."); return; }
    wizKnob = d > 0 ? 1 : -1; wizMoveBase = currentDetent(); msg = "Knob checked. It now moves the motor in small steps.";
  } else if (a == "pedalstart") {
    wizPulseBase = (long)pulseCount; countingPulses = true; wizPulses = 0; msg = "Now pedal exactly 10 full turns, stop, and press 'I have done 10'.";
  } else if (a == "pedaldone") {
    if (wizPulseBase < 0) { sendError("Press 'Start counting' first."); return; }
    long n = (long)pulseCount - wizPulseBase;
    if (n < 5 || n > 600) { wizPulseBase = -1; countingPulses = false; sendError(String("Counted ") + String(n) + " pulses in 10 turns, which cannot be right. Check the magnet and sensor, then try again."); return; }
    wizPulses = (int)n; wizPulseBase = -1; countingPulses = false; msg = "Speed sensor saved.";
  } else if (a == "finish") {
    if (webServer.hasArg("dist")) {
      int d = webServer.arg("dist").toInt();
      if (d < 50 || d > 2000) { sendError("Distance per pedal turn must be between 50 and 2000 cm."); return; }
      distPerTurnCm = d;
    }
    BikeOptions o;
    const bool withOptions = webServer.hasArg("ctrl");
    if (withOptions) { const char* bad = readOptions(o); if (bad) { sendError(bad); return; } }
    const char* why = wizardFinish();
    if (why) { sendError(why); return; }
    if (withOptions) applyOptions(o);
    lastResult = restartAt ? "Setup is complete. The bike is restarting to use the new control mode." : "Setup is complete. The bike is ready to ride."; lastResultOk = true;
    msg = lastResult;
  } else if (a == "cancel") {
    wizardCancel("cancelled from the web page"); msg = "Setup cancelled.";
  } else { sendError("Unknown request."); return; }
  sendJson(200, String("{\"ok\":true,\"message\":\"") + jsonEscape(msg.c_str()) + "\"}");
}

void handleLog() {
  setupTouch();
  uint32_t from = (uint32_t)strtoul(webServer.arg("from").c_str(), nullptr, 10);
  uint32_t next = 0;
  bool gap = false;
  size_t n = BikeLog.copyFrom(from, webBuf, 2048, &next, &gap);
  webServer.sendHeader("X-Next", String((unsigned long)next));
  webServer.sendHeader("X-More", next < BikeLog.total() ? "1" : "0");
  webServer.sendHeader("X-Gap", gap ? "1" : "0");
  webServer.sendHeader("Cache-Control", "no-store");
  sendWebBuf("text/plain; charset=utf-8", n);
}

// The whole log as a text file
void handleLogFile() {
  setupTouch();
  uint32_t total = BikeLog.total();
  uint32_t from = total > (uint32_t)LOG_RING_BYTES ? total - LOG_RING_BYTES : 0;
  webServer.sendHeader("Content-Disposition", "attachment; filename=bike-log.txt");
  webServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  webServer.send(200, "text/plain; charset=utf-8", "");
  while (true) {
    uint32_t next = 0;
    bool gap = false;
    size_t n = BikeLog.copyFrom(from, webBuf, 2048, &next, &gap);
    if (n == 0) break;
    webServer.sendContent(webBuf, n);
    from = next;
  }
  webServer.sendContent("");                           // end of the chunked reply
}

// The button was pressed while a change was waiting: apply and save it.
void applyPendingSettings() {
  int oldLow = softMinBound(), oldHigh = softMaxBound(), oldTravel = travelRange;
  for (int i = 0; i < N_SETTINGS; i++) *SETTINGS[i].value = pendingVals[i];
  saveSettings();
  pendingActive = false;

  if (travelRange != oldTravel) tunedEnds &= ~TUNED_HIGH;      // a new travel range is meant to set the high end at the next calibration
  bool changed = (softMinBound() != oldLow) || (softMaxBound() != oldHigh) || (travelRange != oldTravel);
  if (calibrated) {                          // keep the stored calibration inside the new limits
    clampExtents();
    clampLimits();
    saveLimits();
    target = constrain(target, (float)potMin, (float)potMax);   // the motor is live now: the target must stay inside too
  }
  String msg = String("Saved. The safe positions are now ") + String(hardPotMin) + " to " + String(hardPotMax)
             + ". The bike will work between " + String(softMinBound()) + " and " + String(softMaxBound()) + ".";
  if (changed) {
    msg += calibrated
      ? " Because the limits changed, please recalibrate the bike (Calibration, at the top of this page)."
      : " Please calibrate the bike before riding (Calibration, at the top of this page).";
  }
  lastResult = msg;
  lastResultOk = true;
  ledSolidUntil = millis() + 2000;
  BikeLog.printf("Web: settings saved. Hard limits %d..%d, allowances %d (low) and %d (high).\n", hardPotMin, hardPotMax, allowLow, allowHigh);
}

// Recalibrate from the page, without a restart. After the confirmation the bike warns for 10 seconds: the motor is off, the
// light blinks slowly and the page counts down. Then the calibration runs. It does not return to loop() before it is done,
// so no web request is answered while the motor moves.
const uint32_t RECAL_WARN_MS   = 10000;
const uint32_t RECAL_IGNORE_MS = 1000;      // the end of the confirming press or turn (or a double press) must not cancel
uint32_t recalAt = 0;                       // when the motor starts
int32_t  recalDetent = 0;                   // knob position: turning it from here cancels
uint32_t recalDownAt = 0;                   // the button is down since (0 = it is up)
bool     recalSeenUp = false;               // the button has been up since the confirmation

void runRecalibrationRequest() {
  pendingActive = false;

  // Check the starting position first, while the page is still connected (nothing moves here)
  int sp = readPot();
  if (((travelRange > 0 || (tunedEnds == (TUNED_LOW | TUNED_HIGH) && recalKeep)) ? (sp < ADC_GUARD) : (sp < limitLowStop() + 20)) || sp > limitHighStop() - 20) {
    lastResult = String("Calibration did not start. The resistance is at the very end of its travel (the sensor reading is ")
               + String(sp) + "). Move it toward the middle first, then try again. Nothing was changed.";
    lastResultOk = false;
    setupTouch();
    return;
  }

  if (editMode != EDIT_NONE) editCancel();
  stopMotor();
  recalWaiting = true;
  recalAt = millis() + RECAL_WARN_MS;
  recalDetent = currentDetent();
  recalDownAt = 0;
  recalSeenUp = false;
  lastResult = "";
  pinMode(PIN_STATUS_LED, OUTPUT);
  ledPendingShown = false;
  setupTouch();
  BikeLog.printf("Recalibration confirmed. The motor will move in 10 seconds: keep clear of the bike. To cancel, %s.\n",
                 knobHasButton ? "press the button" : "turn the knob");
}

void recalCancel(const char* where) {
  recalWaiting = false;
  recalKeep = true;
  digitalWrite(PIN_STATUS_LED, LOW);
  lastDetent = currentDetent();                        // the cancelling turn must not also move the resistance
  swallowPress = digitalRead(PIN_ENC_SW) == LOW;       // and neither must the cancelling press
  if (calibrated && !fault) resetControlState(target);
  lastResult = String("The calibration was cancelled ") + where + ". Nothing was changed.";
  lastResultOk = false;
  BikeLog.printf("Calibration cancelled %s.\n", where);
}

void recalRun() {
  recalWaiting = false;
  digitalWrite(PIN_STATUS_LED, HIGH);
  if (recalPower && recalPower != motorPowerPct) {
    motorPowerPct = recalPower;
    prefs.begin("bikecfg", false);
    prefs.putInt("pwr", motorPowerPct);
    prefs.end();
    BikeLog.printf("Motor power is now %d percent.\n", motorPowerPct);
  }
  calibrated = loadCalibration();                      // the previous calibration, for comparison
  const bool ok = calibrate();
  recalKeep = true;
  const String text = calibrationText(ok);
  if (ok) {
    resetLag();                                        // start learning the start-up lag afresh
    resetControlState((potMin + potMax) / 2.0f);       // then the motor goes to mid-range
    ledSolidUntil = millis() + 2000;
  } else {
    BikeLog.println("The calibration did not finish and was not changed.");
    calibrated = loadCalibration();                    // keep working with the previous calibration, if there was one
    if (calibrated) resetControlState(readPot());
  }
  digitalWrite(PIN_STATUS_LED, LOW);
  lastDetent = currentDetent();
  swallowPress = digitalRead(PIN_ENC_SW) == LOW;       // a press during the calibration means nothing afterwards
  storeCalReport(ok, text);
  lastResult = String(ok ? "Calibration finished. " : "The calibration did not finish. ") + text;
  lastResultOk = ok;
  setupTouch();
}

// Called every pass of loop(). Returns true while the countdown has the bike to itself (or the calibration just ran).
bool recalStep(uint32_t now) {
  if (!recalWaiting) return false;
  const bool down = (digitalRead(PIN_ENC_SW) == LOW);
  if (!down) { recalSeenUp = true; recalDownAt = 0; }
  if ((int32_t)(recalAt - now) > (int32_t)(RECAL_WARN_MS - RECAL_IGNORE_MS)) {
    recalDetent = currentDetent();
    if (down) recalSeenUp = false;
  } else if (abs((int)(currentDetent() - recalDetent)) >= 1) {
    recalCancel("at the bike");
    return true;
  } else if (down && recalSeenUp) {
    if (recalDownAt == 0) recalDownAt = now | 1;
    else if (now - recalDownAt >= 30) { recalCancel("at the bike"); return true; }
  }
  digitalWrite(PIN_STATUS_LED, ((now / 400) % 2) == 0 ? HIGH : LOW);
  if ((int32_t)(now - recalAt) >= 0) recalRun();
  return true;
}

void wizardStart();
void factoryReset();
// The user confirmed at the bike: do what was waiting
void confirmPending() {
  pendingActive = false;
  if (pendingKind == PEND_RECAL) runRecalibrationRequest();
  else if (pendingKind == PEND_TUNE) tuneStart();
  else if (pendingKind == PEND_SETUP) wizardStart();
  else if (pendingKind == PEND_RESET) factoryReset();
  else if (pendingKind == PEND_OPTS) { applyOptions(pendingOpts); lastResult = restartAt ? "Options saved. The bike is restarting." : "Options saved."; lastResultOk = true; }
  else applyPendingSettings();
}

// ---------------------------------------------------------------------
// Joining the home Wi-Fi (normal mode)
// ---------------------------------------------------------------------
void wifiBegin() {
  WiFi.persistent(false);                              // do not write the Wi-Fi settings to flash
  WiFi.setHostname(WEB_HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  pinMode(PIN_STATUS_LED, OUTPUT);
  webOn = true;
  webWasUp = false;
  webLastTry = millis();
}

void wifiStop() {
  webOn = false;
  webWasUp = false;
  MDNS.end();
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);
}

// The routes of the normal page (registered once). Every route is protected by WEB_PAGE_PASSWORD, if one is set.
void webServerStart() {
  if (!webRoutesDone) {
    webRoutesDone = true;
    addGuardedRoute("/",            HTTP_GET,  handleBikeRoot);
    webServer.on("/ping", HTTP_GET, handlePing);
    addGuardedRoute("/api/schema",  HTTP_GET,  handleSchema);
    addGuardedRoute("/api/state",   HTTP_GET,  handleState);
    addGuardedRoute("/api/stage",   HTTP_POST, handleStage);
    addGuardedRoute("/api/save",    HTTP_POST, handleSaveApps);
#if ENABLE_BLE_FTMS
    addGuardedRoute("/api/normal",  HTTP_POST, handleMakeNormal);
#endif
    addGuardedRoute("/api/cancel",  HTTP_POST, handleCancel);
    addGuardedRoute("/api/exit",    HTTP_POST, handleExit);
    addGuardedRoute("/api/log",     HTTP_GET,  handleLog);
    addGuardedRoute("/api/cmd",     HTTP_POST, handleCmd);
    addGuardedRoute("/api/wiz",     HTTP_POST, handleWizard);
    addGuardedRoute("/api/opts",    HTTP_POST, handleOptions);
    addGuardedRoute("/api/tune",    HTTP_POST, handleTune);
    addGuardedRoute("/log.txt",     HTTP_GET,  handleLogFile);
    webServer.onNotFound([]() { webServer.send(404, "text/plain", "Not found"); });
    webServer.begin();
  }
}

// Normal mode is only served while the motor is not moving. A web request can hold the program up for seconds (a slow
// phone, a weak signal), and the motor is stopped by this same program: it must not be left running meanwhile.
bool webMotorIdle() {
  if (wizardActive || !calibrated || fault || recalWaiting) return true;   // the motor is off in these cases
  return controlMode == CONTROL_FULLSPEED ? state == ST_IDLE : holding;
}

// Light: fast blink while a change waits for confirmation, solid for 2 s after it was applied.
void webLed(uint32_t now) {
  if (pendingActive) {
    digitalWrite(PIN_STATUS_LED, ((now / 150) % 2) == 0 ? HIGH : LOW);
    ledPendingShown = true;
  } else if ((int32_t)(ledSolidUntil - now) > 0) {
    digitalWrite(PIN_STATUS_LED, HIGH);
    ledPendingShown = true;
  } else if (ledPendingShown) {
    digitalWrite(PIN_STATUS_LED, LOW);
    ledPendingShown = false;
  }
}

// Called every pass of loop() in normal mode
extern uint32_t wizLastUse;
extern const uint32_t WIZ_IDLE_MS;
void wizardCancel(const char* why);

void webLoop(uint32_t now) {
  if (!webOn) return;

  bool up = (WiFi.status() == WL_CONNECTED);
  if (up && !webWasUp) {
    webWasUp = true;
    MDNS.end();
    if (MDNS.begin(WEB_HOSTNAME)) MDNS.addService("http", "tcp", 80);
    memLog("bike.local name");
    BikeLog.printf("Web: joined '%s', signal %d dBm. Open http://%s or http://%s.local  (free memory %lu bytes)\n",
                  wifiSsid.c_str(), (int)WiFi.RSSI(), WiFi.localIP().toString().c_str(), WEB_HOSTNAME, (unsigned long)ESP.getFreeHeap());
  } else if (!up && webWasUp) {
    webWasUp = false;
    webLastTry = now;
    BikeLog.println("Web: the Wi-Fi connection was lost. The bike keeps working and tries to rejoin.");
  } else if (!up && (now - webLastTry) >= WIFI_RETRY_MS) {
    webLastTry = now;
    BikeLog.printf("Web: not connected to '%s', trying again.\n", wifiSsid.c_str());
    WiFi.disconnect(false, false);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  }

  expirePendingIfDue();
  if (pendingActive && confirmByKnob() && pendingProgress() >= confirmClicks) {
    lastDetent = currentDetent();            // the confirming clicks must not also move the resistance
    confirmPending();
  }
  webLed(now);
  if (restartAt && (int32_t)(now - restartAt) >= 0) restartNow("restart requested on the web page");

  if (wizardActive && millis() - wizLastUse > WIZ_IDLE_MS) wizardCancel("not used for 10 minutes");
  if (up && webMotorIdle()) webServer.handleClient();
}

// Power-on: join the saved network and wait for it. Returns 1 = connected, 0 = could not connect, 2 = skipped by the
// owner (button pressed, or the knob turned a couple of clicks): the bike carries on and keeps trying in the background.
int wifiBootWait() {
  const char* skipHow = knobHasButton ? "Press the button" : "Turn the knob 2 clicks";
  BikeLog.printf("Wi-Fi: joining '%s' (waiting up to %lu s). %s to skip the wait and ride now.\n", wifiSsid.c_str(),
                (unsigned long)(WIFI_BOOT_WAIT_MS / 1000), skipHow);
  wifiBegin();
  int32_t base = currentDetent();
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < WIFI_BOOT_WAIT_MS) {
    if (WiFi.status() == WL_CONNECTED) { digitalWrite(PIN_STATUS_LED, LOW); return 1; }
    digitalWrite(PIN_STATUS_LED, (((millis() - t0) / 250) % 2) == 0 ? HIGH : LOW);
    bool skip = (digitalRead(PIN_ENC_SW) == LOW) || abs((int)(currentDetent() - base)) >= 2;
    if (skip) { digitalWrite(PIN_STATUS_LED, LOW); return 2; }
    delay(20);
  }
  digitalWrite(PIN_STATUS_LED, LOW);
  return 0;
}

// ---------------------------------------------------------------------
// Entering setup mode
// ---------------------------------------------------------------------
bool setupRequested() {
  // 1) asked for with the serial command 'setup'
  if (takeFlag("bootSetup")) return true;
  // 2) the button held down while the bike is switched on. Held for 10 s: the passwords are reset as well.
  if (digitalRead(PIN_ENC_SW) == LOW) {
    uint32_t t0 = millis();
    while (digitalRead(PIN_ENC_SW) == LOW && millis() - t0 < 10000) delay(10);
    if (millis() - t0 >= 10000) passwordReset();
    if (millis() - t0 >= SETUP_HOLD_MS) return true;
  }
  // Without a button the power-on knob gesture is recognised after start-up (see bootGestureFeed()).
  return false;
}

void setupModeBegin() {
  setupMode = true;
  pinMode(PIN_STATUS_LED, OUTPUT);
  setCpuFrequencyMhz(160);                              // slower processor = less current (setup mode does not need the speed)
  detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));   // the speed sensor is not needed here: one less interrupt source while the radio is busy
  WiFi.persistent(false);                               // do not write the Wi-Fi settings to flash (flash writes can upset the interrupts)
  WiFi.setAutoReconnect(false);                         // a failed network must not keep retrying: that moves the radio channel
  WiFi.onEvent(onWifiEvent);
  WiFi.mode(WIFI_AP_STA);                               // the setup network, plus the ability to try the home network
  bool apOk = WiFi.softAP(SETUP_AP_SSID, apPassword.c_str(), 1, 0, 2);   // channel 1, visible, at most 2 phones
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.setSleep(false);                                 // no modem sleep while the owner is setting up: a sleeping radio misses the router's answers
  IPAddress ip = WiFi.softAPIP();
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", ip);              // every web address leads to this page (opens it by itself on most phones)

  webServer.on("/", HTTP_GET, handleSetupRoot);
  webServer.on("/ping", HTTP_GET, handlePing);
  webServer.on("/api/wifi/status", HTTP_GET, handleWifiStatus);
  webServer.on("/api/wifi/scan", HTTP_GET, handleWifiScan);
  webServer.on("/api/wifi/connect", HTTP_POST, handleWifiConnect);
  webServer.on("/api/wifi/forget", HTTP_POST, handleWifiForget);
  webServer.on("/api/wifi/skip", HTTP_POST, handleWifiSkip);
  webServer.on("/api/exit", HTTP_POST, handleExit);
  webServer.onNotFound(handleRedirect);
  webServer.begin();
  WiFi.setScanTimeout(10000);                           // a search that never reports back counts as failed after 10 s
  wifiScanRequest();                                    // search now, before a phone joins: the page then opens with the list

  setupLastActivity = millis();
  BikeLog.println();
  BikeLog.println(autoSetup ? "=== SETUP MODE, opened automatically (the motor and Bluetooth are off) ===" : "=== SETUP MODE (the motor and Bluetooth are off) ===");
  if (setupWhy.length()) BikeLog.printf("Why: %s\n", setupWhy.c_str());
  BikeLog.printf("Free memory: %lu bytes. Quick test page: http://192.168.4.1/ping\n", (unsigned long)ESP.getFreeHeap());
  BikeLog.printf("Wi-Fi network: %s   password: %s   %s\n", SETUP_AP_SSID, apPassword.c_str(), apOk ? "" : "(Wi-Fi failed to start!)");
  BikeLog.println("Connect a phone to it, then open http://192.168.4.1 if the page does not open by itself, and enter your home Wi-Fi.");
  if (autoSetup) {
    BikeLog.printf("To ride without Wi-Fi now: %s (or wait %lu minutes without using the page).\n",
                  knobHasButton ? "press the button" : "turn the knob 2 clicks", (unsigned long)(AUTO_SETUP_IDLE_MS / 60000));
  }
}

// The setup opened by itself: why (plain words), then the setup network
void autoSetupBegin(const String& why) {
  autoSetup = true;
  setupWhy = why;
  calibrated = loadCalibration();
  setupModeBegin();
}

// Runs instead of the normal loop while in setup mode
void setupLoop() {
  uint32_t now = millis();
  dnsServer.processNextRequest();
  webServer.handleClient();
  wifiTestStep(now);
  wifiScanStep(now);

  static int lastStations = 0;               // phones currently joined to the Bike-Setup network
  int stations = WiFi.softAPgetStationNum();
  if (stations != lastStations) {
    BikeLog.printf("Setup: phones joined to %s: %d (running for %lu s)\n", SETUP_AP_SSID, stations, (unsigned long)(now / 1000));
    lastStations = stations;
    if (stations > 0) BikeLog.println("Setup: if the page does not open by itself, open a browser and go to http://192.168.4.1");
  }
  if (stations > 0) setupLastActivity = now;  // someone is connected: not idle

  // An automatic setup can be left at the bike: press the button (or turn the knob 2 clicks) to ride without Wi-Fi
  if (autoSetup) {
    static bool wasDown = true;              // starts "down" so the press that may have started things is not counted
    bool down = (digitalRead(PIN_ENC_SW) == LOW);
    if (down && !wasDown) { setFlag("wifiSkip"); restartNow("button pressed during the automatic setup: riding without waiting for Wi-Fi"); }
    wasDown = down;
    static int32_t baseDetent = currentDetent();
    if (abs((int)(currentDetent() - baseDetent)) >= 2) { setFlag("wifiSkip"); restartNow("knob turned during the automatic setup: riding without waiting for Wi-Fi"); }
  }

  // LED: slow blink = setup mode, fast blink = trying a network
  bool ledOn;
  if (wtState == WT_CONNECTING)  ledOn = ((now / 150) % 2) == 0;
  else if (wtState == WT_OK)     ledOn = true;
  else                           ledOn = ((now / 500) % 2) == 0;
  digitalWrite(PIN_STATUS_LED, ledOn ? HIGH : LOW);

  delay(2);                                  // give the Wi-Fi and system tasks time to run
  if (restartAt && (int32_t)(now - restartAt) >= 0) restartNow("'Finish' or 'Ride now' was pressed on the page");
  const uint32_t idleLimit = autoSetup ? AUTO_SETUP_IDLE_MS : SETUP_IDLE_TIMEOUT_MS;
  static bool warned = false;
  int32_t sinceActivity = (int32_t)(now - setupLastActivity);      // signed: a stale clock can never look like a huge idle time
  uint32_t idleMs = sinceActivity < 0 ? 0 : (uint32_t)sinceActivity;
  if (idleMs < idleLimit - 30000) warned = false;
  else if (!warned && idleMs >= idleLimit - 30000) {
    warned = true;
    BikeLog.println("Setup: nothing has happened for a while. Setup ends in 30 seconds unless a phone joins or the page is used.");
  }
  if (idleMs > idleLimit) {
    if (autoSetup) setFlag("wifiSkip");        // do not open setup again at once: ride (Bluetooth, and Wi-Fi in the background)
    restartNow(autoSetup ? "the automatic setup was not used: riding without waiting for Wi-Fi" : "setup mode was idle for 10 minutes");
  }
}

#endif  // ENABLE_WEB

#if ENABLE_WEB
// Power-on gesture: turn the knob BOOT_GESTURE_CLICKS clicks one way, then BOOT_GESTURE_CLICKS back the other
// way (either direction first). It looks for two "swings" rather than a running total, so a few accidental
// clicks beforehand do not matter. Feed it the clicks turned since the last call; true = gesture done.
int32_t gesSum = 0, gesLo = 0, gesHi = 0, gesExtreme = 0;
int     gesFirstDir = 0;

void bootGestureReset() { gesSum = gesLo = gesHi = gesExtreme = 0; gesFirstDir = 0; }

bool bootGestureFeed(int32_t delta) {
  gesSum += delta;
  if (gesFirstDir == 0) {
    if (gesSum < gesLo) gesLo = gesSum;
    if (gesSum > gesHi) gesHi = gesSum;
    if (gesSum - gesLo >= BOOT_GESTURE_CLICKS)      { gesFirstDir = +1; gesExtreme = gesSum; }   // rose by a full swing
    else if (gesHi - gesSum >= BOOT_GESTURE_CLICKS) { gesFirstDir = -1; gesExtreme = gesSum; }   // fell by a full swing
    return false;
  }
  if (gesFirstDir > 0) { if (gesSum > gesExtreme) gesExtreme = gesSum; return (gesExtreme - gesSum) >= BOOT_GESTURE_CLICKS; }
  if (gesSum < gesExtreme) gesExtreme = gesSum;
  return (gesSum - gesExtreme) >= BOOT_GESTURE_CLICKS;
}
#endif

// ======================================================================
// Setup
// ======================================================================
// Plain-language reason for the last restart (so a mystery reboot can be diagnosed from the serial monitor)
const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power switched on";
    case ESP_RST_SW:       return "software restart (the sketch asked for it)";
    case ESP_RST_PANIC:    return "CRASH (a program error). Look just above this line for 'Guru Meditation Error'";
    case ESP_RST_INT_WDT:  return "CRASH (interrupt watchdog: an interrupt kept the processor busy)";
    case ESP_RST_TASK_WDT: return "CRASH (task watchdog: the program stopped responding)";
    case ESP_RST_WDT:      return "CRASH (watchdog)";
    case ESP_RST_BROWNOUT: return "BROWN-OUT (the supply voltage dipped; use a stronger power supply or a better cable)";
    case ESP_RST_EXT:      return "reset button / EN pin";
    case ESP_RST_DEEPSLEEP:return "woke from deep sleep";
    default:               return "unknown";
  }
}

void setup() {
  BikeLog.begin(115200);
  delay(500);
  BikeLog.printf("\nLast restart: %s\n", resetReasonText());
  loadBikeProfile();                             // direction, sensor etc. found by the setup wizard
  loadSettings();                                // hard limits etc. from flash (before anything uses them)
  loadCalReport();                               // result of the last calibration started from the setup page
  memLog("start");
  BikeLog.printf("Firmware: exercise bike %s (motor controller + speed sensor + BLE FTMS + home Wi-Fi web page with live log)\n", FIRMWARE_TAG);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_POT, ADC_11db);

  pinMode(PIN_MOTOR_A, OUTPUT);
  pinMode(PIN_MOTOR_B, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_MOTOR_A, LOW);
  digitalWrite(PIN_MOTOR_B, LOW);
  digitalWrite(PIN_ENABLE, LOW);                // keep the driver off until everything is set up

  if (controlMode == CONTROL_FULLSPEED) {
    BikeLog.println("Control mode: FULL SPEED (no PWM; predicted braking + timed pulses)");
  } else {
#if PWM_ON_INPUTS
  ledcAttach(PIN_MOTOR_A, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_MOTOR_B, PWM_FREQ, PWM_BITS);
  drive(0);
  digitalWrite(PIN_ENABLE, HIGH);               // ENABLE held HIGH; speed comes from the inputs
  BikeLog.println("Control mode: PWM with PID, PWM on INPUT pins (enable held HIGH, idle = brake)");
#else
  ledcAttach(PIN_ENABLE, PWM_FREQ, PWM_BITS);   // PWM on the enable pin only
  drive(0);
  BikeLog.println("Control mode: PWM with PID, PWM on ENABLE pin (inputs are direction only, idle = coast)");
#endif
  }

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);           // harmless when no button is fitted
  encState = ((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B)) & 0x03;
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  pinMode(SENSOR_PIN, INPUT_PULLUP);            // wheel speed sensor
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onPulse, SENSOR_EDGE);
  BikeLog.printf("Speed sensor on GPIO %d: circumference %.3f m, %d magnet(s) -> %.3f m per pulse.\n",
                SENSOR_PIN, WHEEL_CIRCUMFERENCE_M, MAGNETS_PER_REV, DIST_PER_PULSE_M);
#if ENABLE_WEB
  loadWifiCreds();
  if (calReportText.length()) {
    BikeLog.printf("Last calibration from the web page: %s %s\n", calReportOk ? "OK." : "DID NOT FINISH.", calReportText.c_str());
    signalCalReport();
  }
  if (setupRequested()) {                       // button held while switching on (or the 'setup' command)
    calibrated = loadCalibration();
    autoSetup = false;
    setupWhy = "";
    setupModeBegin();
    return;                                     // no motor control, no Bluetooth in this session
  }
  // A bike that has no calibration yet calibrates itself once, before any radio is started.
  // The one-time run is skipped if the sensor reads at its very end (nothing connected, or a wiring fault).
  const int  potNow = readPot();
  const bool firstStart = !hasSavedCalibration() && potNow > ADC_GUARD && potNow < 4095 - ADC_GUARD;
  if (firstStart) {
    if (calibrationCountdown("First start: the bike calibrates itself once.")) {
      runBootCalibration();
    } else {
      BikeLog.println("Calibration cancelled at the bike.");
      saveCalReport(false, "The calibration was cancelled at the bike during the 10 second warning. Nothing was changed.");
    }
  }

  // ---- Wi-Fi: join the saved home network. If there is none, or it cannot be joined, open the setup network. ----
  bool skipOnce = takeFlag("wifiSkip");         // "ride now" was chosen last time (or the automatic setup was not used)
  if (wifiSsid.length() == 0) {
    if (!wifiDisabled && !skipOnce) {
      BikeLog.println("Wi-Fi: no home network is saved, so the setup network is opened.");
      autoSetupBegin("No home Wi-Fi has been saved yet.");
      return;
    }
    BikeLog.println("Wi-Fi: no home network is saved (Bluetooth only). To add one, hold the button while switching on, or send 'setup'.");
  } else if (skipOnce) {
    BikeLog.printf("Wi-Fi: not waiting for '%s' this time. It is tried in the background.\n", wifiSsid.c_str());
    wifiBegin();
    memLog("Wi-Fi started");
    webServerStart();
    memLog("web server");
  } else {
    int joined = wifiBootWait();
    if (joined == 0) {
      BikeLog.printf("Wi-Fi: could not join '%s' within %lu s, so the setup network is opened.\n", wifiSsid.c_str(), (unsigned long)(WIFI_BOOT_WAIT_MS / 1000));
      wifiStop();
      autoSetupBegin(String("The bike could not join the Wi-Fi network '") + wifiSsid + "'.");
      return;
    }
    if (joined == 2) BikeLog.println("Wi-Fi: skipped. The bike keeps trying in the background.");
    memLog("Wi-Fi joined");
    webServerStart();
    memLog("web server");
  }
#endif
#if ENABLE_BLE_FTMS
  bleInit();
  memLog("Bluetooth");
#else
  BikeLog.println("BLE FTMS is compiled out (ENABLE_BLE_FTMS 0).");
#endif

  BikeLog.println(knobHasButton && BUTTON_SHORTCUTS ? "Hold the button 2 s (or send 'c') to calibrate."
                                : "Calibrate from the web page (or send 'c'). Setup mode: see the notes at the top of the sketch.");
  BikeLog.println("Serial: c, d, p, v, m, l, h, s, +N/-N clicks, tNNNN, res N, host on|off, trip, setup, wifi, wififorget, limits, setmin N, setmax N, limitsreset, e (edit limits), x (cancel), lag, lagreset. Line ending: Newline.");
  BikeLog.printf("Hard limits: %d..%d (the bike keeps within %d..%d of them; change them on the setup page)\n",
                hardPotMin, hardPotMax, softMinBound(), softMaxBound());

  loadLag();                                    // learned start-up lags from the last session (if any)
  loadStops();                                  // and the learned stop corrections

  if (loadCalibration()) {
    calibrated = true;
    BikeLog.printf("Loaded calibration: working limits %d .. %d (extents %d .. %d)\n", potMin, potMax, calMin, calMax);
    resetControlState(readPot());
  } else {
    BikeLog.println("No calibration saved: motor left off. Use Recalibrate on the web page (or send 'c').");
  }

  if (bootCalMoveToMid && calibrated) {          // after a start-up calibration the mechanism is parked past its low end
    target = (potMin + potMax) / 2.0f;
    holding = false;
    BikeLog.println("Moving to mid-range after the calibration.");
  }

#if ENABLE_WEB
  // Power-on window (no button, or not set up yet): for a few seconds the knob is reserved for the "enter setup mode" gesture.
  if (!knobHasButton || !bikeSetUp) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, HIGH);
    lastDetent = currentDetent();
    bootGestureReset();
    bootWindowEnd = millis() + BOOT_GESTURE_MS;
    BikeLog.printf("For %lu s the light is on: turn the knob %d clicks one way, then %d back, to enter setup mode.\n",
                  (unsigned long)(BOOT_GESTURE_MS / 1000), BOOT_GESTURE_CLICKS, BOOT_GESTURE_CLICKS);
  }
#endif
}

// ======================================================================
// Target adjustment + serial command handling
// ======================================================================

// Same effect as turning the real encoder by 'clicks' detents
void applyClicks(int32_t clicks) {
  if (fault) return;
  static uint32_t lastClickMs = 0;
  uint32_t nowMs = millis();
  int mult = (lastClickMs != 0 && (nowMs - lastClickMs) < FAST_TURN_MS) ? FAST_TURN_MULT : 1;   // quick turning = bigger steps
  lastClickMs = nowMs;
  if (abs(clicks) > 1) mult = FAST_TURN_MULT;                  // several clicks seen at once (or typed as +N) are a fast turn
  target += clicks * STEP_PER_DETENT * mult * ENC_DIRECTION * (RESISTANCE_RISES_WITH_POT ? 1 : -1);
  target = constrain(target, (float)potMin, (float)potMax);   // stay in range
#if ENABLE_BLE_FTMS
  gradeKnobTurned();
#endif
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char first = cmd[0];

  if (cmd == "help" || cmd == "?") {
    BikeLog.println("Commands: c (calibrate), d (motor test), p (pot monitor), v (telemetry), m (middle), l (low limit), h (HIGH limit: moves the motor), s (stop here), +N / -N clicks, tNNNN, res N, host on|off, trip, ble, wifi, wifi on|off, wififorget, setup, limits, setmin N, setmax N, limitsreset, e (edit limits), x (cancel), lag, lagreset, passreset (serial only), help");
    return;
  }
  if (first == 'c') { doCalibrationAndSettle(); return; }

  // Limit commands first: 'setmin'/'setmax' start with 's' and 'limits' with 'l', which are also
  // single-letter commands below.
  if (cmd == "passreset") { passwordReset(); return; }      // serial only (not in the web page's allow-list)
  if (cmd == "lag") {
    BikeLog.printf("Start-up lag (learned): up %lu ms, down %lu ms (defaults %lu / %lu ms)\n",
                  (unsigned long)lagUp, (unsigned long)lagDown,
                  (unsigned long)LAG_UP_MS, (unsigned long)LAG_DOWN_MS);
    BikeLog.printf("Stop corrections (learned, PWM mode): up %+.0f, down %+.0f\n", stopCorr[1], stopCorr[0]);
    return;
  }
  if (cmd == "lagreset") {
    resetLag();
    resetStops();
    BikeLog.println("Learned stop corrections cleared.");
    BikeLog.printf("Learned lag cleared: back to defaults (up %lu ms, down %lu ms).\n",
                  (unsigned long)lagUp, (unsigned long)lagDown);
    return;
  }
  if (cmd == "setup") {
#if ENABLE_WEB
    prefs.begin("bikecfg", false);
    prefs.putInt("bootSetup", 1);
    prefs.end();
    restartNow("serial command 'setup' (entering setup mode)");
#else
    BikeLog.println("The setup web page is compiled out (ENABLE_WEB 0).");
#endif
    return;
  }
#if ENABLE_WEB
  if (cmd == "wifi" || cmd == "wifi off" || cmd == "wifi on" || cmd == "wififorget") {
    if (cmd == "wifi off") {
      wifiStop();
      BikeLog.println("Wi-Fi switched off until the next restart (or 'wifi on'). Use it to check whether the radio disturbs the motor or the pot reading ('d', 'p').");
    } else if (cmd == "wifi on") {
      if (wifiSsid.length() == 0) BikeLog.println("No Wi-Fi network is saved. Hold the button while switching on, or send 'setup'.");
      else { wifiBegin(); webServerStart(); BikeLog.printf("Wi-Fi: joining '%s' in the background.\n", wifiSsid.c_str()); }
    } else if (cmd == "wififorget") {
      clearWifiCreds(false);
      BikeLog.println("The saved Wi-Fi was forgotten. After a restart the bike opens the setup network by itself (send 'setup' to open it now).");
    } else {
      BikeLog.printf("Wi-Fi: saved network '%s'%s. This session: %s", wifiSsid.length() ? wifiSsid.c_str() : "(none)", wifiDisabled ? " (Bluetooth only was chosen)" : "",
                    !webOn ? "Wi-Fi is off.\n" : (WiFi.status() == WL_CONNECTED ? "" : "not connected yet.\n"));
      if (webOn && WiFi.status() == WL_CONNECTED)
        BikeLog.printf("connected, signal %d dBm, address %s (http://%s.local), free memory %lu bytes.\n", (int)WiFi.RSSI(), WiFi.localIP().toString().c_str(), WEB_HOSTNAME, (unsigned long)ESP.getFreeHeap());
    }
    return;
  }
#endif
  if (cmd == "ble") {
#if ENABLE_BLE_FTMS
    BikeLog.printf("BLE FTMS: %s, app control %s, advertising name '%s'\n",
                  bleConnected ? "app connected" : "no app connected", ftmsControlGranted ? "granted" : "not granted", BLE_DEVICE_NAME);
    if (bikeDataCount > 0) {
      BikeLog.printf("Bike data: %lu packets sent. Last one (%d bytes, flags 0x%02X%02X):", (unsigned long)bikeDataCount, lastBikeDataLen, lastBikeData[1], lastBikeData[0]);
      for (int i = 0; i < lastBikeDataLen; i++) BikeLog.printf(" %02X", lastBikeData[i]);
      BikeLog.println();
    } else {
      BikeLog.printf("Bike data: none sent yet. It goes out once a second while an app is connected; the flags will be %02X %02X.\n",
                    ftmsBikeDataFlags() & 0xFF, ftmsBikeDataFlags() >> 8);
    }
    BikeLog.printf("Extras for apps: resistance level %s, estimated power %s (from the %s)\n",
                  bleReportRes ? "ON" : "off", bleReportPower ? "ON" : "off", pwrTable ? "measured table" : "two-number formula");
    if (ftmsLastOp >= 0)
      BikeLog.printf("Last app request: %02X -> %s (%lu s ago)\n", ftmsLastOp, ftmsResultName(ftmsLastResult),
                    (unsigned long)((millis() - ftmsLastAtMs) / 1000));
    else
      BikeLog.println("No app request received yet. (The app must send Request Control, 00, before anything else.)");
#else
    BikeLog.println("BLE FTMS is compiled out (ENABLE_BLE_FTMS 0).");
#endif
    return;
  }
  if (cmd == "trip") {
    tripBasePulses = curCount;
    BikeLog.println("Trip distance reset.");
    return;
  }
  if (cmd.startsWith("host")) {
    String arg = cmd.substring(4);
    arg.trim();
    if (arg == "on")       hostMode = true;
    else if (arg == "off") hostMode = false;
    else { BikeLog.println("Usage: host on   or   host off"); return; }
    BikeLog.printf("Host mode %s.\n", hostMode ? "ON (SPD/RES lines every HOST_REPORT_MS, motor telemetry off)" : "OFF");
    return;
  }
  if (cmd.startsWith("res")) {
    // Resistance level in percent of the working range: 'res 40' or 'res40'
    if (!calibrated) { BikeLog.println("Calibrate first (send 'c')."); return; }
    String arg = cmd.substring(3);
    arg.trim();
    if (arg.length() == 0) {
      BikeLog.printf("Resistance level: %.0f%% (pot %d, target %.0f)\n", potToLevel((float)readPot()), readPot(), target);
      return;
    }
    if (fault)                  { BikeLog.printf("Fault active. Send 'm' or %s to clear it.\n", CLEAR_FAULT_HINT); return; }
    if (editMode != EDIT_NONE)  { BikeLog.println("Finish or cancel the limit edit first ('e' / 'x')."); return; }
    float lvl = constrain((float)arg.toFloat(), 0.0f, 100.0f);
    target = constrain(levelToPot(lvl), (float)potMin, (float)potMax);
    holding = false;
    BikeLog.printf("Resistance level set to %.0f%% (target %.0f).\n", lvl, target);
    return;
  }
  if (cmd == "limits") { printLimits(); return; }
  if (cmd == "limitsreset") {
    if (!calibrated) { BikeLog.println("Calibrate first (send 'c')."); return; }
    if (editMode != EDIT_NONE) { BikeLog.println("Finish or cancel the limit edit first ('e' / 'x')."); return; }
    potMin = calMin;
    potMax = calMax;
    saveLimits();
    target = constrain(target, (float)potMin, (float)potMax);
    holding = false;
    BikeLog.printf("Working limits restored to the calibrated extents. ");
    printLimits();
    return;
  }
  if (cmd.startsWith("setmin") || cmd.startsWith("setmax")) {
    if (!calibrated) { BikeLog.println("Calibrate first (send 'c')."); return; }
    if (editMode != EDIT_NONE) { BikeLog.println("Finish or cancel the limit edit first ('e' / 'x')."); return; }
    int val = (int)cmd.substring(6).toInt();
    if (val <= 0) { BikeLog.println("Usage: setmin 300   or   setmax 3800"); return; }
    bool isMin = cmd.startsWith("setmin");
    if (isMin) potMin = constrain(val, calMin, potMax - MIN_LIMIT_SPAN);
    else       potMax = constrain(val, potMin + MIN_LIMIT_SPAN, calMax);
    int got = isMin ? potMin : potMax;
    if (got != val) BikeLog.printf("Requested %d is outside the allowed range (calibrated extents %d..%d, limits at least %d apart): using %d.\n",
                                  val, calMin, calMax, MIN_LIMIT_SPAN, got);
    saveLimits();
    target = constrain(target, (float)potMin, (float)potMax);
    holding = false;
    BikeLog.printf("Saved. ");
    printLimits();
    return;
  }
  if (first == 'e') { if (editMode == EDIT_NONE) editStart(); else editAdvance(); return; }
  if (first == 'x') { if (editMode != EDIT_NONE) editCancel(); else BikeLog.println("Not editing limits."); return; }

  if (first == 'd') {                       // 'd' = full duty, 'd150' = test at duty 150 (PWM mode)
    int pwmArg = (cmd.length() > 1) ? cmd.substring(1).toInt() : DIR_TEST_PWM;
    directionTest(constrain(pwmArg, 30, 255));
    return;
  }
  if (first == 'p') { potMonitor(); return; }
  if (first == 'v') {
    verbose = !verbose;
    BikeLog.printf("Continuous telemetry %s.\n", verbose ? "ON" : "OFF (quiet once settled)");
    return;
  }

  if (!calibrated) {
    BikeLog.println("Not calibrated. Send 'c' to calibrate first.");
    return;
  }

  if (editMode != EDIT_NONE && (first == 'm' || first == 'l' || first == 'h' || first == 's' || first == 't')) {
    BikeLog.println("Finish or cancel the limit edit first ('e' = accept/advance, 'x' = cancel).");
    return;
  }

  if (first == 'm') {
    if (fault) resetControlState(readPot());
    target = (potMin + potMax) / 2.0f;
    BikeLog.println("Going to mid-range.");
    return;
  }

  if (fault) {
    BikeLog.printf("Fault active. Send 'm' or %s to clear it.\n", CLEAR_FAULT_HINT);
    return;
  }

  if (first == 'l') { target = potMin; BikeLog.println("Going to low limit."); }
  else if (first == 'h') { target = potMax; BikeLog.println("Going to high limit."); }
  else if (first == 's') {
    target = constrain((float)readPot(), (float)potMin, (float)potMax);
    BikeLog.println("Holding current position.");
  }
  else if (first == 't') {
    target = constrain((float)cmd.substring(1).toInt(), (float)potMin, (float)potMax);
    BikeLog.printf("Target set to %.0f\n", target);
  }
  else if (first == '+' || first == '-' || isDigit(first)) {
    int32_t clicks = cmd.toInt();
    if (editMode != EDIT_NONE) applyLimitClicks(clicks);
    else {
      applyClicks(clicks);
      BikeLog.printf("Simulated %ld click(s). Target = %.0f\n", (long)clicks, target);
    }
  }
  else {
    BikeLog.println("Commands (or: help): c, d, p, v, m, l, h, s, +N / -N clicks, tNNNN, res N, host on|off, trip, setup, limits, setmin N, setmax N, limitsreset, e (edit limits), x (cancel), lag, lagreset");
  }
}

// Collects characters until newline, then runs the command
void pollSerial() {
  static String line;
  while (BikeLog.available()) {
    char ch = BikeLog.read();
    if (ch == '\n' || ch == '\r') {
      handleCommand(line);
      line = "";
    } else if (line.length() < 32) {
      line += ch;
    }
  }
}

// ======================================================================
// Loop
// ======================================================================
void loop() {
#if ENABLE_WEB
  if (setupMode) { setupLoop(); return; }
#endif
  static uint32_t lastLoop = 0;
  static uint32_t lastPrint = 0;
  static bool     btnWasDown = false;
  static uint32_t btnDownAt = 0;
  static bool     longHandled = false;
  static bool     pendingClick = false;   // a single click waiting to see whether a second one follows
  static uint32_t pendingClickAt = 0;
  static uint32_t velT = 0;              // speed-estimate window
  static float    velPos = 0;
  static uint32_t settledSince = 0;
  static bool     quietPrinted = false;
  uint32_t now = millis();

  // ---- Serial commands (including simulated encoder clicks) ----
  pollSerial();
#if ENABLE_WEB
  runWebCommand();
#endif
  now = millis();                        // a serial command (for example 'c') can take a long time: refresh the clock
  updateSpeed();                         // wheel speed from the sensor interrupt
#if ENABLE_BLE_FTMS
  bleLoop(now);                          // app commands in, speed/cadence out
#endif
#if ENABLE_WEB
  webLoop(now);                          // the web page (only while the motor is idle). A restart or a confirmation can happen in here
  now = millis();
  if (tuneMode && now - tuneLastUse > TUNE_IDLE_MS && (int32_t)(now - tuneLastUse) > 0) editCancel();      // forgotten
  if (recalStep(now)) return;            // a recalibration is counting down: the motor stays off, a press or a turn cancels
#endif

  // ---- Button ----
  //   click        : go to mid-range / clear a fault   (in limit-edit mode: accept / advance)
  //   double-click : edit the limits with the encoder  (in limit-edit mode: cancel)   } only with
  //                                                                                    } BUTTON_SHORTCUTS 1
  //   hold 2 s     : calibrate                         (in limit-edit mode: cancel)
  bool btnDown = (digitalRead(PIN_ENC_SW) == LOW);
  if (btnDown) buttonSeen = true;
#if ENABLE_WEB
  if (wizardActive) { pendingClick = false; longHandled = true; btnWasDown = btnDown; }   // during setup a press only proves the button
#endif
  if (swallowPress) {                    // this press cancelled a recalibration: it does nothing else
    pendingClick = false; longHandled = true; btnWasDown = btnDown;
    if (!btnDown) swallowPress = false;
  }
  if (btnDown && !btnWasDown) {          // pressed
    btnDownAt = now;
    longHandled = false;
  }
  if (BUTTON_SHORTCUTS && btnDown && !longHandled && (now - btnDownAt >= LONG_PRESS_MS)) {
    longHandled = true;
    pendingClick = false;
#if ENABLE_WEB
    if (pendingActive) { btnWasDown = true; return; }       // a web change waits for a single click: a long press does nothing
#endif
    if (editMode != EDIT_NONE) editCancel();
    else doCalibrationAndSettle();
    btnWasDown = true;                   // wait for release
    return;
  }
  if (!btnDown && btnWasDown && !longHandled && (now - btnDownAt > 30)) {   // a short click just ended
    if (BUTTON_SHORTCUTS && pendingClick && (now - pendingClickAt) <= DOUBLE_CLICK_MS) {   // second click: double-click
      pendingClick = false;
#if ENABLE_WEB
      if (pendingActive) { btnWasDown = btnDown; return; }                  // not a confirmation
#endif
      if (editMode != EDIT_NONE) editCancel();
      else editStart();
    } else {
      pendingClick = true;
      pendingClickAt = now;
    }
  }
  btnWasDown = btnDown;
  if (pendingClick && !btnDown && (now - pendingClickAt) > DOUBLE_CLICK_MS) { // no second click: single click
    pendingClick = false;
#if ENABLE_WEB
    if (pendingActive) { expirePendingIfDue(); if (pendingActive) confirmPending(); return; }   // a web change was waiting: this click confirms it
#endif
    if (editMode != EDIT_NONE) editAdvance();
    else if (calibrated) {
      if (fault) { resetControlState(readPot()); BikeLog.println("Fault cleared."); }
      else target = (potMin + potMax) / 2.0f;
    }
  }
#if ENABLE_WEB
  // ---- The knob is reserved for the setup gesture during the first seconds after switching on ----
  if (bootWindowEnd != 0) {
    if ((int32_t)(now - bootWindowEnd) < 0) {
      int32_t dd = currentDetent();
      if (dd != lastDetent) {
        bool done = bootGestureFeed(dd - lastDetent);
        lastDetent = dd;                       // these clicks are not used for anything else
        if (done) {
          prefs.begin("bikecfg", false);
          prefs.putInt("bootSetup", 1);
          prefs.end();
          restartNow("knob gesture recognised (entering setup mode)");
        }
      }
    } else {
      bootWindowEnd = 0;                       // window over: the knob now sets the resistance
      digitalWrite(PIN_STATUS_LED, LOW);
    }
  }
#endif

  // ---- Reports for the host software ----
  //   normal mode : 'SPD ...' once a second while the wheel is turning
  //   host mode   : 'SPD ...' and 'RES ...' every HOST_REPORT_MS
  static uint32_t lastReport = 0;
  uint32_t reportPeriod = hostMode ? HOST_REPORT_MS : 1000;
  if (now - lastReport >= reportPeriod) {
    lastReport = now;
    static bool wasMoving = false;
    bool moving = speedMs > 0.05f;
    if (hostMode || moving || wasMoving) {      // one last line (speed 0) when the wheel has just stopped
      float wheelRpm = cadenceFromSpeed(speedMs);
      BikeLog.printf("SPD kmh=%.2f ms=%.2f rpm=%.1f trip_m=%.1f pulses=%lu%s\n",
                    speedMs * 3.6f, speedMs, wheelRpm, tripMeters(), (unsigned long)curCount, (wasMoving && !moving) ? "  (stopped)" : "");
    }
    wasMoving = moving;
    if (hostMode && calibrated) {
      int p = readPot();
      BikeLog.printf("RES level=%.0f pos=%d target=%.0f fault=%d\n", potToLevel((float)p), p, target, fault ? 1 : 0);
    }
  }

  // ---- The setup wizard moves the motor itself: no control, knob or button actions meanwhile ----
  if (wizardActive) {
    drive(0);
#if ENABLE_WEB
    wizardKnobStep();
#endif
    lastDetent = currentDetent();
    return;
  }

  // ---- Nothing else happens until calibrated ----
  if (!calibrated) { drive(0); return; }

  // ---- Encoder -> target ----
  const int32_t detent = currentDetent();
  if (detent != lastDetent) {
#if ENABLE_WEB
    if (pendingActive && confirmByKnob()) {
      lastDetent = detent;                     // these clicks confirm a web change: they do not move the resistance
    } else
#endif
    if (bootWindowEnd != 0) {
      lastDetent = detent;                     // gesture window: ignore
    } else if (fault && !knobHasButton) {      // no button: turning the knob a couple of clicks clears a fault
      faultClicks += abs((int)(detent - lastDetent));
      lastDetent = detent;
      if (faultClicks >= FAULT_CLEAR_CLICKS) {
        faultClicks = 0;
        resetControlState(readPot());
        BikeLog.println("Fault cleared (knob turned).");
      }
    } else
    {
      if (editMode != EDIT_NONE) applyLimitClicks(detent - lastDetent);
      else applyClicks(detent - lastDetent);
      lastDetent = detent;
    }
  }

  // ---- Fixed-rate control loop ----
  if (now - lastLoop < LOOP_MS) return;
  float dt = (now - lastLoop) / 1000.0f;
  lastLoop = now;

  int   posI = readPot();
  float pos  = posI;

  // Speed over a 100 ms window, clamped, then lightly filtered
  if (now - velT >= VEL_WINDOW_MS) {
    float raw = (pos - velPos) / ((now - velT) / 1000.0f);
    velocity = 0.5f * velocity + 0.5f * constrain(raw, -MAX_VEL, MAX_VEL);
    velPos = pos;
    velT = now;
  }

  if (fault) { drive(0); controlReset(); return; }

  float err = target - pos;
  if (controlMode == CONTROL_PWM) {
    if (target != lastTarget) pwmNewTarget(pos, err);
    pwmJudgeMove(now, pos, err);
    err = pwmSteerError(pos, err);
  }

  // Hysteresis: once settled inside DEADBAND, stay put until the error exceeds DEADBAND_START.
  // A new target (encoder click etc.) always restarts from the plain DEADBAND.
  if (target != lastTarget) { holding = false; lastTarget = target; }
  bool inHold = (fabsf(err) <= DEADBAND);
  // A settled bike only starts a new move when the error grows past DEADBAND_START and does not come back inside DEADBAND
  // for HOLD_EXIT_CONFIRM_MS. The Wi-Fi radio makes the reading dip for a moment every time the web page asks the bike for
  // something; without this wait, each dip made the motor start a move (and then overshoot back). Only a return to the
  // target cancels the wait: a noisy reading that hovers around DEADBAND_START must not postpone the move for ever.
  // The error is averaged first, so single noisy readings beyond DEADBAND_START do not start the wait.
  if (!holding) holdErrAvg = 0;
  else holdErrAvg += HOLD_AVG_WEIGHT * (err - holdErrAvg);
  if (!holding || inHold) holdExitSince = 0;
  else {
    if (holdExitSince == 0 && fabsf(holdErrAvg) > DEADBAND_START) holdExitSince = now;
    inHold = (holdExitSince == 0) || (now - holdExitSince) < HOLD_EXIT_CONFIRM_MS;
  }
  // full speed: the reading jumps when the motor starts/stops, so don't call that "settled"
  const bool quiet = (controlMode == CONTROL_FULLSPEED) ? (state == ST_IDLE) : true;
  // PWM mode: the position reading can shift while the motor is driven (electrical noise on the sensor wiring), far enough
  // to look as if the target had been reached. So a move that has only just started is not ended merely because the
  // reading is inside DEADBAND; it ends if the reading gets clearly past the target, or after START_BLANK_MS. Once the
  // stop correction is learned the aim allows for that shift, so the move ends a little before the aim: the motor runs on.
  if (controlMode == CONTROL_PWM && wasDriving && (now - driveStartAt) < START_BLANK_MS) {
    const float left = err * lastIntended;                         // still to go, in the direction of the drive
    const bool ahead = (target - moveFromPos) * lastIntended > 0;  // false: the target was moved back behind the start
    const bool learned = stopsLearned(lastIntended > 0);
    if (left > (learned ? STOP_EARLY_CUT : -DEADBAND / 2.0f) || (learned && ahead && (now - driveStartAt) < minRunMs)) {
      inHold = false;
      if (left <= 0 && ahead) err = (float)lastIntended;           // the reading dipped past the aim: keep going, don't reverse
    }
    else if (ahead) inHold = true;       // past the aim on a move that was meant to go this way: stop, don't reverse
  }
  holding = inHold && quiet;

  controlStep(now, posI, err, inHold, dt);

  // Save newly learned lags once the controller has been idle for a few seconds
  if (lagDirty && state == ST_IDLE && (now - lagDirtyAt) > 5000) {
    lagDirty = false;
    saveLag();
    BikeLog.printf("Learned start-up lag saved (up %lu ms, down %lu ms).\n", (unsigned long)lagUp, (unsigned long)lagDown);
  }

  if (stopDirty && holding && !moveOpen && !wasDriving && (now - stopDirtyAt) > STOP_SAVE_MS) {
    stopDirty = false;
    saveStops();
  }

  // ---- Telemetry: print while moving; once settled for 1 s, print one line and go quiet ----
  bool settled = false;
  if (!inHold) { settledSince = 0; quietPrinted = false; }
  else {
    if (settledSince == 0) settledSince = now;
    settled = (now - settledSince) > 1000 && (controlMode != CONTROL_FULLSPEED || state == ST_IDLE);
  }

  if (hostMode) {
    // quiet: the host software gets the SPD / RES lines instead of the motor telemetry
  } else if (verbose || !settled) {
    if (now - lastPrint >= 200) {
      lastPrint = now;
      static const char* names[] = {"IDLE", "RUN", "PULSE", "BRAKE", "SETTLE"};
      if (controlMode == CONTROL_FULLSPEED)
        BikeLog.printf("target=%.0f pos=%d err=%.0f vel=%.0f state=%s\n", target, posI, err, velocity, names[state]);
      else
        BikeLog.printf("target=%.0f pos=%d err=%.0f vel=%.0f int=%.1f\n", target, posI, err, velocity, integral);
    }
  } else if (!quietPrinted) {
    quietPrinted = true;
    BikeLog.printf("Settled at pos=%d (target %.0f). Telemetry paused; send 'v' for continuous output.\n",
                  posI, target);
  }
}

/*
 * TUNING GUIDE (both modes)
 *  1. Run 'd' from mid-range first. Both directions should show a large pot change of opposite sign.
 *     If not, fix the motor power/wiring before tuning anything else.
 *  2. Calibrate ('c') with the supply easy to unplug.
 *  3. Wrong direction fault: run the setup wizard again. Encoder reversed: flip ENC_DIRECTION.
 *  4. Overshoots on approach: raise BRAKE_TAU_UP / BRAKE_TAU_DOWN or BRAKE_MARGIN. Stops short: lower them.
 *  5. Hunting or restarting at the target: raise DEADBAND / DEADBAND_START.
 *     A single slow click (STEP_PER_DETENT, smaller than DEADBAND) may not move the motor: lower DEADBAND if it should.
 *  6. Calibration stops too early: raise STALL_MS or lower STALL_RANGE.
 *
 * FULL-SPEED mode
 *  - Small corrections undershoot: raise PULSE_MS_PER_COUNT or lower PULSE_FREE_COUNTS.
 *    They overshoot: do the opposite.
 *  - Pulses learn the start-up lag per direction (LAG_* are only starting values). If a move down does
 *    nothing and then faults, raise LAG_DOWN_MS (the 'd' test reports the real lag).
 *  - Drifts when idle: set HOLD_BRAKE to true.
 *
 * PWM mode
 *  - PID: set Ki = 0, Kd = 0 and raise Kp until it reaches targets quickly; add Kd to damp overshoot.
 *  - Won't start for small errors: raise MIN_PWM_UP/DOWN. Stutters on approach: raise COAST_MIN_MS / STOP_SPEED.
 *  - Test first with MAX_PWM ~150 on a new motor/driver.
 */
