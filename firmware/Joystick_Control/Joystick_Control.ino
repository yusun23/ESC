/*
 * joystick_throttle_nano.ino
 * ---------------------------------------------------------------------------
 * Arduino Nano: reads one axis of an analog thumbstick and sends a throttle
 * signal to Sheldon's DIY BEMF ESC (esc_bemf_328p.c).
 *
 * WHAT THE ESC EXPECTS (checked in esc_bemf_328p.c, INPUT_MODE_RC = 1):
 *   - Input pin PB0 / ICP1 (DIP pin 14), 5 V logic.
 *   - RC servo pulse: 1000 us = 0 % throttle, 2000 us = 100 %.
 *   - Pulses shorter than 800 us or longer than 2200 us are ignored.
 *   - No valid pulse for 100 ms  -> ESC turns the motor off (failsafe).
 *   - To ARM, the ESC must see throttle below 3 % (about 1030 us) for 0.5 s.
 *   - Motor starts above 5 % (about 1050 us), stops below 3 %.
 * So this sketch outputs a normal 50 Hz servo pulse with the Servo library.
 *
 * STICK BEHAVIOUR
 *   - Stick at rest (centre)  = 0 % throttle (1000 us). Let go -> motor stops.
 *   - Push forward            = more throttle, full forward = 100 %.
 *   - Pull back               = 0 % (the ESC only spins one way).
 *   - A deadband around centre stops jitter from creeping the motor.
 *
 * SAFETY
 *   - Sends 1000 us from power-on. The stick must be at rest at startup
 *     (that is also when the centre is measured). If it is pushed, the sketch
 *     keeps sending 0 % and waits until you let go.
 *   - Optional kill button: pressing the joystick's built-in button (SW)
 *     cuts throttle to 0 % immediately and locks it. To unlock, let the stick
 *     return to centre and press the button again.
 *
 * BOARD SETTINGS (Arduino IDE 2): Tools > Board > Arduino AVR Boards >
 *   Arduino Nano. Processor: ATmega328P (if upload fails, try
 *   "ATmega328P (Old Bootloader)"). Upload with the normal Upload button.
 *
 * WIRING
 *   Joystick GND  -> Nano GND
 *   Joystick +5V  -> Nano 5V
 *   Joystick VRy  -> Nano A1   (the forward/back axis; use A0 for VRx)
 *   Joystick SW   -> Nano D2   (optional kill button)
 *   Nano D3       -> ESC PB0   (ATmega328P DIP pin 14, "PWM" on schematic)
 *   Nano GND      -> ESC GND   (MUST be connected, or the signal won't work)
 * ---------------------------------------------------------------------------
 */

#include <Servo.h>

/* ---------------- settings you may want to change ---------------- */
const uint8_t  JOY_PIN        = A1;   // joystick axis used for throttle
const uint8_t  BUTTON_PIN     = 2;    // joystick SW (kill button), to GND
const bool     USE_BUTTON     = true; // harmless if SW is not wired
const uint8_t  THROTTLE_PIN   = 3;    // signal out to the ESC

// If pushing the stick forward does nothing and pulling back gives
// throttle, flip this to true.
const bool     INVERT_AXIS    = false;

const int      DEADBAND       = 40;   // ADC counts around centre = 0 %
const int      END_MARGIN     = 15;   // counts short of the end = 100 %
const int      MAX_CENTER_OFF = 30;  // centre must read 512 +/- this

const int      PULSE_MIN_US   = 1000; // 0 %   (matches ESC RC_MIN_US)
const int      PULSE_MAX_US   = 2000; // 100 % (matches ESC RC_MAX_US)

// Maximum throttle limit in percent. Start low while testing!
const int      MAX_THROTTLE_PCT = 100;

// Throttle may rise at most this many per-mille per 20 ms loop
// (25 -> 0 to 100 % in 0.8 s). Throttle DROPS are instant.
const int      RISE_PER_LOOP  = 25;

const bool     SERIAL_DEBUG   = true; // print values at 115200 baud
/* ----------------------------------------------------------------- */

Servo esc;
int  center   = 512;
int  thrNow   = 0;       // current output, per-mille 0..1000
bool locked   = true;    // true = forced 0 %

int readStick()
{
  // average 4 reads to cut noise
  long sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(JOY_PIN);
  int v = sum / 4;
  return INVERT_AXIS ? 1023 - v : v;
}

bool buttonPressed()
{
  return USE_BUTTON && digitalRead(BUTTON_PIN) == LOW;
}

void sendThrottle(int perMille)
{
  int us = PULSE_MIN_US +
           (long)perMille * (PULSE_MAX_US - PULSE_MIN_US) / 1000;
  esc.writeMicroseconds(us);
}

// stick position -> throttle 0..1000 (per-mille)
int stickToThrottle(int v)
{
  int start = center + DEADBAND;          // edge of the deadband
  int full  = 1023 - END_MARGIN;          // full forward
  if (v <= start) return 0;
  if (v >= full)  return 1000;
  return (long)(v - start) * 1000 / (full - start);
}

void setup()
{
  // Set 1000 us BEFORE attach, so the very first pulse is already 0 %.
  esc.writeMicroseconds(PULSE_MIN_US);
  esc.attach(THROTTLE_PIN, PULSE_MIN_US, PULSE_MAX_US);

  if (USE_BUTTON) pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  if (SERIAL_DEBUG) Serial.begin(115200);

  // Measure the centre. Wait (sending 0 %) until the stick is near the
  // middle and steady, so a pushed stick at power-on can't start the motor.
  while (true) {
    long sum = 0;
    int lo = 1023, hi = 0;
    for (uint8_t i = 0; i < 32; i++) {
      int v = readStick();
      sum += v;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
      delay(5);
    }
    int avg = sum / 32;
    if (abs(avg - 512) <= MAX_CENTER_OFF && (hi - lo) < 20) {
      center = avg;
      break;
    }
    if (SERIAL_DEBUG) {
      Serial.print(F("Let go of the stick... reading "));
      Serial.println(avg);
    }
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); // blink = waiting
  }

  if (SERIAL_DEBUG) {
    Serial.print(F("Centre = "));
    Serial.println(center);
  }

  // Hold 0 % for 1 s so the ESC arms (it needs 0.5 s of zero).
  delay(1000);
  locked = false;
}

void loop()
{
  static bool lastButton = false;
  int v      = readStick();
  int target = stickToThrottle(v);
  target = (long)target * MAX_THROTTLE_PCT / 100;

  // Kill button: press -> lock at 0 %. Press again with stick at rest -> unlock.
  bool b = buttonPressed();
  if (b && !lastButton) {
    if (!locked)            locked = true;
    else if (target == 0)   locked = false;
  }
  lastButton = b;
  if (locked) target = 0;

  // Limit how fast throttle rises; drop immediately.
  if (target > thrNow + RISE_PER_LOOP) thrNow += RISE_PER_LOOP;
  else                                 thrNow  = target;

  sendThrottle(thrNow);
  digitalWrite(LED_BUILTIN, locked ? HIGH : LOW);  // LED on = locked

  if (SERIAL_DEBUG) {
    static uint8_t n = 0;
    if (++n >= 10) {                                // print 5x a second
      n = 0;
      Serial.print(F("stick="));    Serial.print(v);
      Serial.print(F(" throttle=")); Serial.print(thrNow / 10);
      Serial.print(F("% pulse="));
      Serial.print(PULSE_MIN_US + (long)thrNow * (PULSE_MAX_US - PULSE_MIN_US) / 1000);
      Serial.println(locked ? F("us LOCKED") : F("us"));
    }
  }

  delay(20);   // one update per servo frame (50 Hz)
}
