# Hardware and pin assignments

These assignments come from the supplied `Src/main.c`; they are not a verified schematic.

## Vehicle LEDs

| Lane | Red | Yellow | Green |
| --- | --- | --- | --- |
| 1 | PE8 | PE7 | PB7 (D0) |
| 2 | PE12 | PE15 | PB10 |
| 3 | PB11 | PA0 | PB0 |
| 4 | PE0 | PE6 | PE10 |

## Inputs and displays

| Function | MCU pin / board label |
| --- | --- |
| Lane 1 potentiometer | PA3 / A0 |
| Lane 2 potentiometer | PC0 / A1 |
| Lane 3 potentiometer | PC3_C / A2 |
| Lane 4 potentiometer | PB1 / A3 |
| 74HC595 data | PA7 / D11 |
| 74HC595 clock | PA5 / D13 |
| 74HC595 latch | PD14 / D10 |
| Digit enables, left to right | PG14 / D2, PE13 / D3, PE14 / D4, PE11 / D5 |
| LCD SCL | PB8 / D15 |
| LCD SDA | PB9 / D14 |
| IR digital output | PG12 / D7 |
| Pedestrian button | PA8 / D6, normally-open switch to GND |
| Emergency clear | Onboard B1 / PC13 |
| Buzzer control | PG9 / D8 |

## Interface assumptions from the source

- Potentiometer outer terminals connect to 3.3 V and GND; wipers connect to the analog inputs.
- Pedestrian input uses an internal pull-up and is active low. B1 is treated as active high.
- The LCD uses software I2C and 7-bit address `0x27` (shifted left in the code). Match the backpack wiring and use suitable pull-ups/logic-level interfacing.
- Seven-segment encoding is active low; digit enables default to active high. Match segment wiring, current-limiting resistors, and digit drivers to the code.
- The buzzer pin is a control signal. The default expects an active-high active buzzer module or appropriate driver; it does not establish that a bare buzzer can be powered directly by the GPIO.
- Use a shared ground and compatible logic levels for external modules.

The upload did not include a schematic, resistor values, display/module part numbers, or photographs. Confirm those details against the actual assembly.
