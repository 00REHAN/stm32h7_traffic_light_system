# Firmware behavior

## Normal cycle

Lanes 1 through 4 run sequentially. Each has a potentiometer-controlled green phase followed by a 2-second yellow phase. During yellow, the next lane also shows yellow while retaining red. The Lane 4-to-Lane 1 pre-yellow indication is suppressed when a pedestrian crossing is queued.

ADC readings are refreshed on a nominal 100 ms schedule and averaged over four samples per channel. Green allocations are latched at startup and at the full-cycle boundary, rather than changing mid-phase.

## Pedestrian crossing

A stable release followed by a stable press adds one request; holding the button does not repeatedly add requests. Debounce is 30 ms. The queue is capped at 255 requests.

After Lane 4 yellow, queued requests are served with all vehicle lights red. Duration is `clamp(2 * requests, 5, 30)` seconds. Requests arriving during WALK wait until the next complete vehicle cycle. A press is a request, not an identified person.

## Emergency mode

The trigger is the stable sequence `HIGH → LOW → HIGH → LOW → HIGH`, with 20 ms debounce per level and no maximum interval between steps. Starting low alone does not trigger the emergency.

All reds blink together (500 ms on / 500 ms off), green and yellow outputs stay off, the buzzer beeps (250 ms on / 250 ms off), and the digit display shows `0000`. The LCD shows emergency status.

B1 clears the alarm. An interrupted vehicle phase restarts as a full green phase for the current lane; an interrupted WALK resumes its remaining time. Another emergency needs a fresh sequence.

## Display and configuration

Each of the four digits represents a lane. Values 0–9 display directly; values above 9 show a blinking tens digit, not a complete two-digit number. Values are capped at 99 before encoding. Waiting times include a queued crossing when the wait crosses the cycle boundary.

Edit constants near the top of `Src/main.c` to adjust:

| Constant | Supplied value |
| --- | --- |
| `CPU_CLOCK_HZ` | 64000000 |
| `MIN_GREEN_TIME`, `MAX_GREEN_TIME` | 5, 20 seconds |
| `YELLOW_TIME` | 2 seconds |
| `PED_SECONDS_PER_PRESS` | 2 seconds |
| `PED_MIN_TIME`, `PED_MAX_TIME` | 5, 30 seconds |
| `DIGIT_ENABLE_ACTIVE_HIGH` | 1 |
| `BUZZER_IS_ACTIVE` | 1 (0 selects a 500 Hz passive-buzzer signal) |
| `BUZZER_ACTIVE_HIGH` | 1 |
| `LCD_I2C_ADDR` | `0x27 << 1` |

Fault codes: 1 = clock configuration mismatch; 2 = ADC initialization failure; 3 = ADC reading failure. The fault path requests all-red lights and halts normal operation. The LCD write routine does not check slave ACKs.

## Hardware validation checklist

These checks are proposed, not recorded test results:

- Resolve the missing `SystemInit` implementation noted in the root README; build Debug and Release from clean output directories.
- Verify each LED, potentiometer, digit, and LCD connection against `HARDWARE.md`.
- Check 5-second and 20-second green limits and cycle-boundary updates.
- Confirm one held pedestrian press adds one request and zero requests skip WALK.
- Confirm requests during WALK are served in the next cycle.
- Check that one HIGH-LOW-HIGH sequence does not activate the alarm, and two do.
- Test B1 recovery during green, yellow, and WALK.
- Verify alarm cadence, display polarity, and actual timing on the board.
