# Design notes

## Pin map (ESP32 DevKit)
| Function | Pins |
|---|---|
| North/South signal (R / Y / G) | GPIO 25 / 26 / 27 |
| East/West signal (R / Y / G) | GPIO 32 / 33 / 23 |
| North sensors (entry / exit) | GPIO 4 / 5 |
| South sensors (entry / exit) | GPIO 13 / 14 |
| East sensors (entry / exit) | GPIO 18 / 19 |
| West sensors (entry / exit) | GPIO 15 / 12 |
| N/S OLED pair, I2C bus 0 | SDA 21, SCL 22 |
| E/W OLED pair, I2C bus 1 | SDA 16, SCL 17 |

All sensor pins use `INPUT_PULLUP` (break-beam output goes LOW when the beam is interrupted). GPIO 34/35/36/39 were avoided because they have no internal pull-up.

## Signal state machine
```
ALL_RED -> NS_GREEN -> NS_YELLOW -> ALL_RED -> EW_GREEN -> EW_YELLOW -> ALL_RED -> ...
```
| Phase | Duration |
|---|---|
| Green | `min(5 + 2 x queue, 20)` seconds |
| Yellow | 3 s |
| All-red clearance | 2 s |

Example green times: queue 0 -> 5 s, 3 -> 11 s, 5 -> 15 s, 8 or more -> 20 s.

## Choosing the next direction (starvation-free)
1. If the *other* direction has any waiting vehicle, serve it.
2. Otherwise, if the current direction still has demand, serve it again.
3. If both are empty, alternate.

## Safety by construction
- Every phase change first drives all six lamps to a known state (`setAllRed()`), then turns on only the new phase, so NS and EW can never be green together.
- The all-red interval between phases clears the junction.
- The FSM is non-blocking (`millis()` timing, no `delay()`), so sensing and display keep running.

## Vehicle counting
- Eight break-beam pairs, one entry and one exit sensor per approach.
- Each sensor has an interrupt handler on the falling edge with a 200 ms debounce. Entry increments that approach's queue, exit decrements it (never below zero).
- Counters are `volatile` and read inside `noInterrupts()` / `interrupts()` to avoid torn reads.

## Design decisions
| Decision | Chosen | Why |
|---|---|---|
| Sensor | IR break beam | Independent of vehicle colour/finish, clean falling edge for interrupts |
| MCU | ESP32 | All GPIO interrupt-capable, two I2C buses, 240 MHz |
| Control | Demand-actuated FSM | Deterministic and verifiable; green time is a direct function of queue count |
| Displays | 4 x SSD1306 OLED | Phase, countdown and queue visible without a laptop |

## Problems solved during build
- **Sensors on GPIO 34/35/36/39 never pulled high:** moved to GPIO 18/19/15/12, which have internal pull-ups.
- **Four OLEDs with one fixed I2C address (0x3C):** split into two buses with a pair on each.
- **Stale vehicle counts:** counters marked `volatile` with protected reads.
- **Program freezing:** replaced a blocking delay with non-blocking `millis()` timing.
- **Debounce strategy:** compared "count on beam break" with "count when beam clears"; kept break-on-arrival with a 200 ms window so a single vehicle can't multi-trigger.

## Bill of materials (approx., LKR)
ESP32 DevKit 1,650 | 8 x IR break-beam 4,400 | 4 x traffic LED modules 480 | 4 x 0.96" OLED 2,400 | breadboard 300 | jumpers 250 | wooden base 300 = about 9,780
