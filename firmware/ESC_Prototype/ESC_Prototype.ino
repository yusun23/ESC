/*
  ESC_Direct.ino  |  ATmega328P, MiniCore, internal 8 MHz, no bootloader
  Simple Circuit's forced ramp and direct comparator commutation, adapted
  for this PCB. https://simple-circuit.com/arduino-brushless-dc-motor-controller/
  Active-high IR2101 inputs. Static high side and 10 kHz low-side PWM.
  Nano D3 -> PB0/ICP1, shared ground. Separate LED on PD2.
  Upload using the ISP programmer with motor power disconnected.
  PB7 drives the B high side. The chip must use the internal oscillator.
  Bench prototype only. No overcurrent or temperature trip. No propeller.
  Verify gate signals with the power stage disabled. Do not run on direct
  6S. Use a current-limited supply, fuse and independent disconnect.

  Hold below 1030 us for 0.5 s to arm. Start at 1050 us or above.
  Return to centre after any stop. Normal idle is dark.
  PD2 stays on after the first accepted comparator interrupt.
  Repeating flashes with gates off in this sketch
    1   No new commutation within about 0.75 ms
    2   Malformed throttle pulse
    3   No valid throttle pulse for over 60 ms
*/
#include <Arduino.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <util/delay.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 8000000UL
#error Select MiniCore ATmega328P with the 8 MHz internal clock
#endif

#define AH _BV(PD4)
#define AL _BV(PD3)
#define BH _BV(PB7)
#define BL _BV(PD5)
#define CH _BV(PB2)
#define CL _BV(PB1)
#define LED _BV(PD2)
#define DM (AH | AL | BL)
#define BM (BH | CH | CL)

const uint16_t STOP_US = 1030, START_US = 1050;
const uint8_t A_PWM = 1, B_PWM = 2, C_PWM = 4, PWM_ON = 8;
const uint8_t RISE = 3, FALL = 2, A_IN = 1, B_IN = 0, C_IN = 255;
static volatile uint8_t stepIndex;
static volatile bool lost;

// Timer2 owns the low-side pulses. Bits 0..2 select at most one output.
// ATmega328P I/O addresses 0x1e = GPIOR0, 0x0b = PORTD, 0x05 = PORTB.
// These two short handlers preserve all registers and status flags.
ISR(TIMER2_COMPA_vect, ISR_NAKED) {
  asm volatile(
    "sbi 0x1e,3\n\t"
    "sbic 0x1e,0\n\tsbi 0x0b,3\n\t"
    "sbic 0x1e,1\n\tsbi 0x0b,5\n\t"
    "sbic 0x1e,2\n\tsbi 0x05,1\n\treti");
}
ISR(TIMER2_COMPB_vect, ISR_NAKED) {
  asm volatile(
    "cbi 0x1e,3\n\t"
    "sbic 0x1e,0\n\tcbi 0x0b,3\n\t"
    "sbic 0x1e,1\n\tcbi 0x0b,5\n\t"
    "sbic 0x1e,2\n\tcbi 0x05,1\n\treti");
}

static inline __attribute__((always_inline)) void allOff() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TIMSK0 = 0;
    ACSR = _BV(ACI);
    GPIOR0 = 0;
    PORTD &= ~(DM | LED);
    PORTB &= ~BM;
  }
}

// Independent timeout. Never leave the final pair energized on loss of edges.
ISR(TIMER0_COMPA_vect) {
  lost = true;
  allOff();
}

// PD6 is neutral (+). A rising comparator output means the phase fell.
// Columns hold high-side bits, low-side bits, PWM selector, sense and edge.
struct Sector { uint8_t hd, hb, ld, lb, pwm, sense, edge; };
const Sector sequence[6] = {
  { AH,  0, BL,  0, B_PWM, C_IN, RISE }, // A+ B-   C on PD7
  { AH,  0,  0, CL, C_PWM, B_IN, FALL }, // A+ C-   B on PC0
  {  0, BH,  0, CL, C_PWM, A_IN, RISE }, // B+ C-   A on PC1
  {  0, BH, AL,  0, A_PWM, C_IN, FALL }, // B+ A-   C on PD7
  {  0, CH, AL,  0, A_PWM, B_IN, RISE }, // C+ A-   B on PC0
  {  0, CH, BL,  0, B_PWM, A_IN, FALL }  // C+ B-   A on PC1
};

// Called with the comparator interrupt masked. PWM may run during setup.
static inline __attribute__((always_inline)) void bldc_move(uint8_t s) {
  const Sector &p = sequence[s];
  uint8_t d = (PORTD & ~DM) | p.hd, b = (PORTB & ~BM) | p.hb;
  uint8_t dp = d | p.ld, bp = b | p.lb, m = p.pwm;
  asm volatile("" : "+r"(d), "+r"(b), "+r"(dp), "+r"(bp), "+r"(m));
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (lost) return;  // A timeout may have interrupted the debounce.
    if (GPIOR0 & PWM_ON) { d = dp; b = bp; m |= PWM_ON; }
    GPIOR0 = m;
    PORTD = d;
    PORTB = b;
    TCNT0 = 0;
  }
  stepIndex = s;
  if (p.sense == C_IN) ADCSRB = 0;
  else { ADMUX = p.sense; ADCSRB = _BV(ACME); }
  ACSR = p.edge | _BV(ACI);
  _delay_us(1);  // Allow comparator mux to settle.
}

// Direct commutation. No PWM window, sector prediction or half-step delay.
ISR(ANALOG_COMP_vect) {
  const uint8_t edge = ACSR & 3;
  ACSR = edge;                   // Mask self before allowing PWM and timeout.
  sei();
  const uint8_t expected = edge == RISE ? _BV(ACO) : 0;
  // Like the reference, require ten matching reads. Bound the loop so a
  // stuck comparator cannot trap the controller inside the interrupt.
  uint8_t hits = 0;
  for (uint8_t n = 0; n < 16 && hits < 10; ++n)
    if ((ACSR & _BV(ACO)) == expected) ++hits;

  if (hits == 10) {
    uint8_t s = stepIndex + 1;
    bldc_move(s == 6 ? 0 : s);
  }
  cli();
  if (!lost) {
    if (hits == 10) {
      PORTD |= LED;
      ACSR = (ACSR & 3) | _BV(ACI) | _BV(ACIE);
    } else {
      ACSR = edge | _BV(ACIE);   // Preserve a fresh edge during debounce.
    }
  }
}

// Timer1 captures the joystick independently. Only foreground code uses it.
static uint32_t nowUs, lastGood;
static uint16_t tick, rise, width;
static uint8_t rcFault;
static uint16_t throttle() {
  wdt_reset();
  uint16_t t = TCNT1;
  nowUs += (uint16_t)(t - tick);
  tick = t;
  if (TIFR1 & _BV(ICF1)) {
    uint16_t stamp = ICR1;
    bool up = TCCR1B & _BV(ICES1);
    TCCR1B ^= _BV(ICES1);
    TIFR1 = _BV(ICF1);
    if (up) rise = stamp;
    else {
      uint16_t us = stamp - rise;
      if (us >= 850 && us <= 2150) {
        width = us;
        lastGood = nowUs;
        rcFault = 0;
      } else rcFault = 2;
    }
  }
  if (!(TCCR1B & _BV(ICES1)) && (uint16_t)(TCNT1 - rise) > 2300) {
    TCCR1B |= _BV(ICES1);
    TIFR1 = _BV(ICF1);
    rcFault = 2;
  }
  if (nowUs - lastGood > 60000UL && !rcFault) rcFault = 3;
  return rcFault ? 0 : width;
}

static void waitForStart(uint8_t reason) {
  uint32_t idle = nowUs, since = nowUs;
  bool armed = false;
  for (;;) {
    uint16_t us = throttle();
    if (!us) armed = false;
    if (!armed) {
      if (!us || us >= STOP_US) idle = nowUs;
      else if (nowUs - idle >= 500000UL) armed = true;
    }
    uint8_t slot = ((nowUs - since) >> 17) & 15;
    if (slot >= 4 && slot < 4 + 2 * reason && !(slot & 1)) PORTD |= LED;
    else PORTD &= ~LED;
    if (armed && us >= START_US) { PORTD &= ~LED; return; }
  }
}

static bool holdUs(uint16_t duration) {
  uint16_t start = TCNT1;
  while ((uint16_t)(TCNT1 - start) < duration)
    if (throttle() < STOP_US) return false;
  return true;
}

// All high sides off before charging the bootstrap capacitors.
static bool recharge(uint16_t us) {
  allOff();
  _delay_us(6);
  PORTD |= AL | BL;
  PORTB |= CL;
  bool ok = holdUs(us);
  allOff();
  _delay_us(6);
  return ok;
}

static uint8_t runMotor() {
  lost = false;
  OCR2B = 2;
  if (!recharge(5000)) return rcFault;
  // Keep the board's low-duty alignment and ramp that already spin it up.
  for (uint8_t n = 0; n < 200; ++n) {
    bldc_move(0);
    if (!holdUs(940) || !recharge(40)) return rcFault;
  }
  uint8_t s = 0;
  for (uint16_t us = 6000; us > 500; us -= us / 40) {
    OCR2B = us <= 1875 ? 8 : us <= 3250 ? 7 : us <= 4625 ? 6 : 5;
    s = s == 5 ? 0 : s + 1;
    bldc_move(s);
    if (!holdUs(us)) return rcFault;
  }

  // Apply the next pair once. From here only the comparator advances it.
  bldc_move(s == 5 ? 0 : s + 1);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCNT0 = 0;
    TIFR0 = _BV(OCF0A);
    TIMSK0 = _BV(OCIE0A);
    ACSR = (ACSR & 3) | _BV(ACI) | _BV(ACIE);
  }
  while (!lost) {
    uint16_t us = throttle();
    if (us < STOP_US) return rcFault;
    // Same Nano command bands, nominal low-side duty of 6 to 10 percent.
    OCR2B = 5 + (us >= 1288) + (us >= 1525) + (us >= 1763) + (us >= 1950);
  }
  return 1;
}

int main() {
  cli();
  MCUSR = 0;
  wdt_disable();
  TIMSK0 = TIMSK1 = TIMSK2 = 0;
  TCCR0A = TCCR0B = TCCR1A = TCCR1B = TCCR2A = TCCR2B = 0;
  allOff();
  DDRD = DM | LED;
  DDRB = BM;
  PORTB |= _BV(PB0);
  DDRC = PORTC = 0;
  PRR = ADCSRA = ADCSRB = ADMUX = 0;
  DIDR0 = _BV(ADC0D) | _BV(ADC1D);
  DIDR1 = _BV(AIN0D) | _BV(AIN1D);
  TCCR0B = _BV(CS01) | _BV(CS00);  // 8 us per tick
  OCR0A = 94;                      // About 0.75 ms without commutation
  TCCR1B = _BV(ICNC1) | _BV(ICES1) | _BV(CS11);
  OCR2A = 99;
  OCR2B = 2;
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(WGM22) | _BV(CS21);
  TIFR0 = TIFR1 = TIFR2 = 0xff;
  TIMSK2 = _BV(OCIE2A) | _BV(OCIE2B);
  wdt_enable(WDTO_15MS);
  sei();
  uint8_t reason = 0;
  for (;;) {
    waitForStart(reason);
    reason = runMotor();
    allOff();
  }
}
