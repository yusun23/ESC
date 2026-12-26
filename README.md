# ESC — Sensorless Brushless Motor Controller

A custom electronic speed controller (ESC) for a three-phase brushless (BLDC) motor. I designed the PCB, which has an ATmega328P, three IR2101 half-bridge gate drivers and six N-channel MOSFETs, and wrote register-level firmware that commutates the motor **without position sensors** by detecting back-EMF zero crossings with the microcontroller's analog comparator. The throttle is a standard RC servo pulse, here generated from a joystick.

**Solo project:** I did the circuit design, PCB layout (Altium Designer), firmware, assembly and bench testing.

<p align="center">
  <img src="images/ESC_Board.jpg" width="48%" alt="Assembled ESC board wired to the motor phases and ISP programmer">
  <img src="images/ESC_Motor_Test.jpg" width="35%" alt="Joystick controlling the brushless motor through the ESC">
</p>

## Key specs

| | |
|---|---|
| Motor | 3-phase brushless outrunner, sensorless |
| Microcontroller | ATmega328P (DIP-28), internal 8 MHz clock, programmed over ISP |
| Gate drivers | 3 × IR2101 high/low-side drivers with bootstrap supplies |
| Power stage | 6 × N-channel HEXFET MOSFETs (30 V, 78 A, TO-220) in a three-phase bridge |
| Supply rails | LM2596 switching regulators for the low-voltage rails |
| Commutation | 6-step trapezoidal, back-EMF zero-cross detection |
| PWM | 10 kHz on the low-side switches |
| Throttle input | 1000–2000 µs RC pulse, captured by hardware |

## How it works

### Power stage
Each motor phase is a half bridge: two MOSFETs driven by one IR2101. The high-side gate is powered by a bootstrap capacitor and diode, so the firmware turns all high sides off and briefly turns the low sides on to charge the bootstrap capacitors before starting. Back-EMF on each phase is sensed through resistor dividers and compared against a virtual neutral point built from the three phases.

### Start-up (open loop)
A stopped sensorless motor produces no back-EMF, so the firmware first **aligns** the rotor by holding one step for about 200 ms, then **forces** it through the six steps with a shrinking delay, from 6 ms down to 0.5 ms per step. Once the motor is spinning fast enough to produce a readable back-EMF, control switches to closed loop.

### Closed-loop commutation
- The analog comparator watches the floating (unpowered) phase against the neutral point. The ADC multiplexer switches which phase it watches at each step.
- A comparator interrupt fires on each zero crossing. It needs 10 matching readings to reject switching noise, then moves to the next of the six steps. From this point only the motor's own back-EMF advances the commutation.
- **PWM:** Timer 2 chops the active low-side switch at 10 kHz. Its two interrupt handlers are **hand-written AVR assembly** (`ISR_NAKED`) that use a spare I/O register (GPIOR0) to choose which phase to switch, so they cost only a few cycles and stay out of the way of the commutation interrupt.
- Throttle sets the PWM duty in five steps.

### Throttle input and safety
- Timer 1 input capture, with its noise canceller enabled, measures the RC pulse width in hardware.
- **Arming:** the throttle must be held at minimum for 0.5 s before the motor will start, so a motor can't spin up the moment power is applied.
- **Fault handling:** all gates switch off, and the status LED flashes a code:

  | Flashes | Fault |
  |---|---|
  | 1 | Commutation stopped: no new zero crossing within about 0.75 ms (Timer 0 watchdog) |
  | 2 | Malformed throttle pulse |
  | 3 | Throttle signal lost for more than 60 ms |

- A 15 ms hardware watchdog resets the chip if the firmware ever hangs.

## Repository structure

```
ESC/
├── firmware/ESC_Prototype/   ATmega328P firmware (Arduino IDE + MiniCore, flashed over ISP)
├── hardware/                 Altium schematic and PCB layout
└── images/                   Photos of the board and the motor test
```

### Building the firmware
Open `firmware/ESC_Prototype/ESC_Prototype.ino` in the Arduino IDE with the [MiniCore](https://github.com/MCUdude/MiniCore) board package. Select **ATmega328P, internal 8 MHz, no bootloader**, and upload with an ISP programmer while the motor power is disconnected.

## Skills demonstrated

Power electronics (three-phase MOSFET bridge, bootstrap gate drive) · sensorless BLDC motor control · bare-metal AVR firmware (timers, input capture, analog comparator, interrupts, watchdog) · inline AVR assembly · fault detection and fail-safe design · PCB design (Altium)

## Status and credits

This is a **bench prototype**. It has no overcurrent or over-temperature protection yet, so it is tested at low duty cycle from a current-limited supply. The forced start-up ramp and direct-comparator commutation are adapted from [Simple Circuit's Arduino BLDC controller](https://simple-circuit.com/arduino-brushless-dc-motor-controller/). Here they are adapted for this PCB.
