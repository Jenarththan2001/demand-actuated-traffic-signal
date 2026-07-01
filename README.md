# Demand-Actuated Traffic Signal

A four-way intersection prototype that adapts its green time to the number of vehicles actually waiting. Eight IR break-beam sensors feed interrupt-driven counters on an ESP32; a non-blocking finite state machine turns the queue length into a green time, and four OLED displays show the phase, countdown and queue for each approach. No fixed timers and no machine learning, just deterministic, verifiable control.

**Period:** June - July 2026 · **Stack:** C++ (Arduino/ESP32) · **Team project (3 members)**

![Prototype close-up](assets/prototype-closeup.jpg)

## Demo
[Watch the demo video (Google Drive)](https://drive.google.com/file/d/14Lb4rCQ7rirnc3sqictyK3chNdpPyiWD/view?usp=sharing)

## Features
- **Queue-based green time:** `green = min(5 + 2 x queue, 20)` seconds, with 3 s yellow and 2 s all-red clearance.
- **Interrupt-driven sensing:** one entry and one exit beam per approach (8 total); falling-edge ISRs with 200 ms debounce increment and decrement each approach's queue.
- **Starvation-free scheduling:** if the opposite direction has any waiting vehicle it is served next; otherwise the current direction is extended; if both are empty the signal alternates.
- **Safe by construction:** every phase change first forces all lamps red and then enables only the new phase, so conflicting greens cannot occur. Right turns are never in conflict because cross traffic is always held red.
- **Non-blocking firmware:** `millis()`-based FSM with OLED refresh every 500 ms and a 1 s serial status line.
- **Standalone display:** two I2C buses carry four SSD1306 OLEDs (a pair per axis) showing state, countdown and queue.

![Full prototype setup](assets/prototype-full-setup.jpg)

![Prototype side view](assets/prototype-side-view.jpg)

## Hardware
| Part | Qty |
|---|---|
| ESP32 DevKit V1 | 1 |
| IR break-beam sensor pair | 8 |
| R/Y/G LED traffic-light module | 4 (wired as N/S and E/W pairs) |
| 0.96" SSD1306 OLED | 4 |
| Breadboard, jumper wires, wooden base | - |

Total build cost was about LKR 9,780. Pin map, state machine details and design decisions are in [docs/design-notes.md](docs/design-notes.md); the full write-up is [docs/design-report.pdf](docs/design-report.pdf).

## Repository layout
```
firmware/traffic_signal_main/   ESP32 sketch
docs/                            Design report (PDF) and design notes (pin map, FSM, decisions)
assets/                         Photos
```

## Build and run
1. Install the Arduino IDE with ESP32 board support.
2. Install the libraries **Adafruit GFX** and **Adafruit SSD1306**.
3. Open `firmware/traffic_signal_main/traffic_signal_main.ino`, select *ESP32 Dev Module*, and upload.
4. Open the serial monitor at 115200 baud to see phase changes and live counts, e.g. `N:2 S:1 E:0 W:3 | NS:3 EW:3`.

## License
MIT
