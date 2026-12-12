# STM32H7 Traffic Light System

### Intelligent Traffic Signal Management System Using ARM Processor

A four-lane embedded traffic-control prototype built on the **NUCLEO-H7A3ZI-Q**, combining adjustable signal timing, pedestrian crossing requests, an IR-triggered emergency mode, and live countdown/status displays.

**ARM Cortex-M7 · Register-level C · ADC · GPIO · SysTick · EXTI · Software I²C**

![Completed four-lane traffic-control prototype with STM32 board, breadboards, LEDs, and LCD](docs/images/hardware-prototype.png)

*Completed hardware prototype, reproduced from Figure 2 of the final project report.*

[Final project report](docs/PROJECT_REPORT.pdf) · [Hardware wiring notes](docs/HARDWARE.md) · [Detailed firmware behavior](docs/BEHAVIOR.md)

## Overview

Conventional fixed-time traffic signals allocate the same intervals regardless of how traffic demand changes. This project demonstrates an alternative: four potentiometers simulate traffic density, and the controller uses their ADC readings to assign each lane a green-light duration. The lanes run sequentially, while emergency events and pedestrian requests introduce additional operating states.

The prototype integrates red/yellow/green indicators for all four lanes, a multiplexed four-digit seven-segment display, a 16×2 I²C LCD, a pedestrian push-button, an IR input, and a buzzer. It demonstrates how sensing, timing, interrupts, and user interfaces can work together on an ARM microcontroller.

The report describes the team's completed hardware and functional testing. Exact timing, pin assignments, and operational details below reflect the firmware supplied with this repository. Traffic density is simulated, and the IR pattern is an emergency demonstration trigger rather than identification of a real ambulance.

## Objectives and features

- Simulate traffic demand independently for four lanes using potentiometers and ADC conversion.
- Assign green durations between **5 and 20 seconds** from the simulated demand.
- Sequence traffic lights so that only one lane receives green at a time.
- Display current-phase and per-lane waiting information.
- Detect a configured IR input sequence and enter an emergency alarm state.
- Queue pedestrian requests and provide an all-red WALK interval.
- Show lane, countdown, pedestrian, and emergency information on the LCD.
- Integrate the peripherals into a single bare-metal embedded application.

UART event logging is described in the report's objectives and methodology. The uploaded application does **not** implement UART event logging, so it is not listed as a working firmware feature here. Likewise, the report's literature review discusses AI and reinforcement learning; this implementation uses a deterministic timing/state-machine approach.

## System architecture

![System block diagram showing traffic-density inputs, emergency and pedestrian inputs, the ARM controller, and signal/display outputs](docs/images/system-block-diagram.png)

*Figure 1 from the final report. Optional peripherals shown in the diagram are architectural possibilities, not a claim that they are enabled in the uploaded firmware.*

| Stage | Description |
| --- | --- |
| Traffic-density input | Four potentiometers provide adjustable analog voltages representing lane demand. |
| ADC processing | The controller reads and averages each input, then converts it into a green duration. |
| Traffic control | A state machine sequences green, yellow, and pedestrian phases. |
| Event handling | EXTI records input edges; SysTick debounces inputs; the main loop processes requests. |
| Signal outputs | Twelve LEDs represent red, yellow, and green for four lanes. |
| Countdown output | A 74HC595 and four digit-enable outputs drive the multiplexed seven-segment display. |
| Status and alarms | The software-I²C LCD displays status; flashing red LEDs and a buzzer indicate emergency mode. |

## Hardware components

| Component | Quantity / configuration | Purpose |
| --- | --- | --- |
| NUCLEO-H7A3ZI-Q | 1 | STM32H7A3ZI ARM Cortex-M7 controller |
| Potentiometers | 4; diagram labels them 10 kΩ | Simulated traffic-density inputs |
| Red, yellow, and green LEDs | 4 of each; 12 total | Vehicle traffic signals |
| Seven-segment display | 4 digits | Lane countdown indications |
| 74HC595 shift register | 1 in the firmware interface | Segment data output |
| IR sensor with digital output | 1 | Emergency input sequence |
| Pedestrian push-button | 1 | Queued crossing requests |
| Onboard B1 button | 1 | Emergency acknowledgement/clear |
| 16×2 I²C LCD | 1 | Lane, timing, pedestrian, and emergency status |
| Buzzer/module and suitable driver | 1 | Audible emergency warning |
| Breadboards, jumpers, resistors, and interface/driver components | As required by the assembly | Prototyping and peripheral connections |
| USB connection | 1 | Board programming, debugging, and power connection |

The report does not provide a complete electrical schematic or exact resistor and peripheral part numbers. Match the electrical interfaces to the actual hardware; refer to [hardware notes](docs/HARDWARE.md) for the assumptions present in the source.

## Pin assignments

### Traffic lights

| Lane | Red | Yellow | Green |
| --- | --- | --- | --- |
| 1 | PE8 | PE7 | PB7 / D0 |
| 2 | PE12 | PE15 | PB10 |
| 3 | PB11 | PA0 | PB0 |
| 4 | PE0 | PE6 | PE10 |

### Inputs and peripheral connections

| Function | MCU pin / board label |
| --- | --- |
| Lane 1 density input | PA3 / A0 |
| Lane 2 density input | PC0 / A1 |
| Lane 3 density input | PC3_C / A2 |
| Lane 4 density input | PB1 / A3 |
| 74HC595 data | PA7 / D11 |
| 74HC595 clock | PA5 / D13 |
| 74HC595 latch | PD14 / D10 |
| Digit enables, left to right | PG14 / D2, PE13 / D3, PE14 / D4, PE11 / D5 |
| LCD SCL | PB8 / D15 |
| LCD SDA | PB9 / D14 |
| IR digital input | PG12 / D7 |
| Pedestrian request | PA8 / D6; normally-open switch to GND |
| Emergency clear | PC13 / onboard B1 |
| Buzzer control | PG9 / D8 |

Potentiometer outer terminals connect to 3.3 V and GND. The pedestrian input uses an internal pull-up; pressing it pulls the input low. The buzzer GPIO is a control output for a suitable module or driver.

## How it works

### 1. Traffic-density sampling and green allocation

The application refreshes ADC readings on a nominal **100 ms** schedule, averaging four samples per channel. The 12-bit ADC value is mapped to a green duration:

```text
green_seconds = 5 + floor(adc_value × 15 / 4095)
```

A low potentiometer reading produces approximately 5 seconds; the maximum reading produces 20 seconds. Allocations are latched at startup and the full-cycle boundary, so turning a potentiometer does not abruptly change the current phase.

### 2. Four-lane sequencing

Lanes 1, 2, 3, and 4 receive green in order. Each green phase is followed by **2 seconds of yellow**. During yellow, the next lane also shows yellow while retaining its red indication. This next-lane indication is suppressed at the Lane 4-to-Lane 1 transition when a pedestrian crossing is queued.

### 3. Pedestrian requests

The button must be released and then pressed; a held button counts once. Inputs use **30 ms debounce**, and the queue is capped at 255 requests.

After Lane 4 yellow, the controller serves queued requests with all vehicle signals red:

```text
WALK duration = clamp(2 × number_of_requests, 5, 30) seconds
```

If no requests are queued, WALK is skipped. Requests received during WALK are held for the next full vehicle cycle. Each press represents a request, not a uniquely counted pedestrian.

### 4. Emergency operation

The IR input must complete this sequence, with each level stable for **20 ms**:

```text
HIGH → LOW → HIGH → LOW → HIGH
```

One HIGH-LOW-HIGH sequence is insufficient. There is no maximum interval between sequence steps.

When triggered:

- All four red LEDs flash together: **500 ms on / 500 ms off**.
- Green and yellow LEDs remain off.
- The buzzer sounds **250 ms on / 250 ms off**.
- The seven-segment display shows `0000`.
- The LCD displays emergency status; an active WALK countdown is paused.

Pressing B1 clears the emergency. The current vehicle lane restarts a full green phase, or an interrupted WALK resumes its remaining time. The firmware does not select a special green route for an ambulance.

### 5. Countdown and LCD output

SysTick runs every **1 ms** and scans the display one digit at a time. Each digit represents a lane. Values from 0 to 9 display directly; larger values show a **blinking tens digit**, rather than a full two-digit number. Waiting estimates include a queued crossing where the wait spans the cycle boundary.

The LCD shows the active lane, signal phase, remaining seconds, and pedestrian queue. During WALK, it shows the crossing countdown plus current and next request counts. Its configured 7-bit I²C address is **`0x27`**.

## Software and tools

| Tool / technique | Role |
| --- | --- |
| STM32CubeIDE | Project configuration, compilation, programming, and debugging |
| C and CMSIS device headers | Register-level peripheral access |
| Cortex-M7 startup assembly and linker scripts | Reset entry, vector table, and memory layout |
| SysTick and EXTI | Periodic timing, display scanning, and input handling |
| Software I²C | LCD backpack communication |
| ST-LINK | Board programming and debugging |
| Device/peripheral documentation | Pin and electrical-interface reference, as described in the report |
| Serial terminal | Listed in the report; UART logging is absent from the uploaded application |

The firmware assumes a **64 MHz HSI CPU clock**, checks that configuration at startup, and uses no RTOS. Vendor HAL/BSP files are retained in the repository, but the managed-build source folders select the bare-metal application and startup rather than those driver source trees.

## Functional results

The following results are **reported by the project team in Section 3.3 of the final report**. They are not new tests performed during README preparation.

| Test | Expected behavior | Reported observation |
| --- | --- | --- |
| Traffic-density input | ADC readings vary with potentiometer position | Verified by changing each potentiometer |
| Density-based timing | Signal timing follows the density inputs | Control implementation tested |
| Signal sequence | Red, yellow, and green transition correctly | Verified during operation |
| Green exclusivity | Only one lane has green at a time | Verified for all four lanes |
| Countdown | Remaining duration is displayed | Verified across signal transitions |
| Emergency detection | Configured IR priority sequence is detected | Verified using emergency inputs |
| Pedestrian request | Push-button requests are detected and processed | Verified during normal operation |
| LCD status | Correct system status is displayed | Verified during implementation |
| Integrated operation | Four lanes and peripherals work together | Verified in end-to-end testing |

The report demonstrates functional integration, but does not provide numerical comparisons of congestion reduction, fuel savings, or emergency response improvements against a fixed-time controller.

## Repository layout

| Path | Contents |
| --- | --- |
| `Src/main.c` | Traffic control, ADC, GPIO, displays, input handling, and alarms |
| `Src/syscalls.c`, `Src/sysmem.c` | C runtime support |
| `Inc/` | Application header directory |
| `Startup/` | Reset handler and interrupt vector table |
| `Drivers/` | Original CMSIS, HAL, and BSP files with their notices/licenses |
| `.project`, `.cproject`, `.settings/` | STM32CubeIDE project metadata |
| `stm32h7_traffic_light_system.launch` | ST-LINK launch configuration |
| `STM32H7A3ZITXQ_FLASH.ld` | Linker script selected by Debug and Release |
| `STM32H7A3ZITXQ_RAM.ld` | Alternative RAM linker script |
| `docs/images/` | Original images extracted from the final report |
| `docs/PROJECT_REPORT.pdf` | Complete final report |
| `docs/HARDWARE.md` | Hardware interface notes |
| `docs/BEHAVIOR.md` | Firmware details and a proposed hardware validation checklist |

## Open, build, and run

1. Clone or download the repository.
2. Import the folder containing `.project` into STM32CubeIDE as an existing Eclipse project.
3. Select `stm32h7_traffic_light_system` and the Debug configuration.
4. Resolve the startup-source issue below before building/running this uploaded source snapshot.
5. Build the project, connect the board through ST-LINK, and launch the supplied debug configuration.
6. Check the wiring and confirm the signal, pedestrian, and emergency behavior on the prototype.

### Source snapshot status

The startup assembly calls `SystemInit` and declares it weak, but **the uploaded source tree has no implementation of `SystemInit`**. Restore the appropriate original system-initialization source into `Src/`, preserving the application's clock assumptions, before treating this snapshot as runnable. The report's hardware test results do not resolve this missing file in the repository upload.

No firmware build or hardware test was performed during repository/documentation preparation. The application, startup, and linker scripts have been preserved. The original compiler version is not recorded; the supplied linker-script comments specify GCC 11 or later for their `READONLY` qualifiers. No CubeMX `.ioc` file was supplied.

## Configuration

Most application settings are near the top of `Src/main.c`.

| Setting | Default |
| --- | --- |
| `CPU_CLOCK_HZ` | 64000000 |
| `MIN_GREEN_TIME` / `MAX_GREEN_TIME` | 5 / 20 seconds |
| `YELLOW_TIME` | 2 seconds |
| `PED_SECONDS_PER_PRESS` | 2 seconds |
| `PED_MIN_TIME` / `PED_MAX_TIME` | 5 / 30 seconds |
| `IR_DEBOUNCE_MS` / `BUTTON_DEBOUNCE_MS` | 20 / 30 ms |
| `DIGIT_ENABLE_ACTIVE_HIGH` | 1 |
| `BUZZER_IS_ACTIVE` | 1; set 0 for the supplied passive-buzzer waveform |
| `BUZZER_ACTIVE_HIGH` | 1 |
| `LCD_I2C_ADDR` | `0x27 << 1` |

## Limitations and future scope

This is an educational tabletop prototype. The report proposes the following extensions:

- Replace potentiometers with IR or ultrasonic sensing for actual vehicle-presence/density estimation.
- Refine timing decisions when traffic demand, emergency events, and pedestrian requests compete.
- Measure transition accuracy, response time, and reliability under varied inputs.
- Compare traffic outcomes quantitatively against a fixed-time controller.
- Add wireless communication for monitoring and coordination.

For this source snapshot, completing and validating startup initialization and implementing the report-described UART event logging are additional practical follow-ups. The software-I²C write routine currently does not check LCD acknowledgement responses.

## Team and academic context

**Microprocessor Lab Mini Project · November 2026**  
Department of Electronics and Communication Engineering  
Manipal Institute of Technology, Manipal, Karnataka, India

| Contributor | Section / roll number |
| --- | --- |
| Ashish Bhagwat | C-51 |
| Palak Joshi | C-52 |
| Mohammed Rehan Saleem | C-53 |

![Manipal Institute of Technology institutional banner reproduced from the report](docs/images/institute-logo.png)

## Report and references

The [complete final report](docs/PROJECT_REPORT.pdf) contains the introduction, literature review, methodology, component selection, functional results, conclusions, future scope, and bibliography. Figures reproduced here are extracted directly from that report.

References listed in the report:

1. A. Agrahari et al., “Artificial Intelligence-Based Adaptive Traffic Signal Control System: A Comprehensive Review,” *Electronics*, vol. 13, no. 19, article 3875, 2024. DOI: `10.3390/electronics13193875`.
2. M. Miletić et al., “A Review of Reinforcement Learning Applications in Adaptive Traffic Signal Control,” *IET Intelligent Transport Systems*, vol. 16, no. 10, pp. 1269–1285, 2022. DOI: `10.1049/itr2.12208`.
3. Federal Highway Administration, *Traffic Signal Timing Manual*, FHWA-HOP-08-024, 2008.
4. Federal Highway Administration, *Signalized Intersections: Informational Guide*, FHWA-SA-13-027, 2013.
5. STMicroelectronics, *STM32H7A3ZI: Arm Cortex-M7 32-bit MCU—Datasheet and Technical Documentation*.

<details>
<summary>Academic appendix: originality-report image</summary>

The image below is reproduced from the report's academic appendix. It is separate from the project's engineering test results.

![Originality-report screenshot supplied in the academic report](docs/images/originality-report.png)

</details>

## Third-party notices

Vendor sources retain their original copyright notices and license files under `Drivers/`. No new license has been assigned to the application code. The institutional banner and academic images are reproduced from the submitted report for project documentation.
