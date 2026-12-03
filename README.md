# AEROSAFE – Airport Baggage Conveyor Monitoring and Fault Detection

OOAD capstone project (CSA1108 – Object Oriented Analysis and Design), SIMATS.
Hardware cum software prototype by **Vino Aldrin E (192511481)**, B.Tech CSE.
Course faculty: Dr. P. V. Pramila.

A small ESP32 conveyor that watches every bag between an entry IR sensor and an exit IR sensor.
If a bag does not reach the exit within 5 seconds, the motor is cut instantly and the laptop
dashboard sounds an alarm. The firmware is written with the State design pattern, straight from
the UML state machine.

![Dashboard](docs/dash_conv.png)

## How it works

1. Press **Start** on the dashboard → conveyor goes to READY and waits for a bag.
2. Entry IR sees a bag → motor runs (CONVEYING) and a 5 s timer starts.
3. Exit IR sees the bag within 5 s → belt runs a bit longer to push it off (CLEARING) → back to READY.
4. Exit not reached in 5 s → relay cut, red LED, **BAGGAGE_STUCK**, siren + voice alert on the laptop.
5. Operator clears the jam and presses **Reset**.

Moving a hand away from the entry sensor is not counted as an exit. The exit only counts if the
exit IR gets blocked after the entry IR has cleared, and not in the 0.4 s right after (false trigger filter).

![State machine](docs/state_machine_esp32.png)

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit | main controller, hosts the web dashboard |
| 2 × IR obstacle sensors | entry and exit of the belt |
| 1-channel 5 V relay (low trigger) | switches the BO motor |
| BO motor + wheel | demo conveyor |
| 18650 Li-ion cell + holder | motor supply through relay COM/NO |
| Green + red LED, 220 Ω resistors | status lights |
| Breadboard, jumper wires | |

### Pins

| Signal | ESP32 pin |
|---|---|
| Entry IR OUT | P32 |
| Exit IR OUT | P33 |
| Green LED | P27 |
| Red LED | P26 |
| Relay IN | P13 (open drain) |

Relay VCC is taken from 5 V (an Arduino 5 V pin was used here) with a common ground to the ESP32.
Motor goes on **NO**, battery + on **COM**, so the motor is off by default.

![Wiring](docs/wiring.png)

## Running it

1. Open `aerosafe_conveyor/aerosafe_conveyor.ino` in Arduino IDE (ESP32 board package installed).
2. Put your hotspot name and password in `WIFI_SSID` / `WIFI_PASS` (2.4 GHz only).
3. Upload, open Serial Monitor at 115200 and note the IP address.
4. Open that IP (or `http://aerosafe.local`) in the laptop browser on the same network.
   If the hotspot isn't found, the ESP32 makes its own network `AEROSAFE` / `aerosafe123` → open `192.168.4.1`.

Keyboard shortcuts on the dashboard: **S** start, **X** emergency stop, **R** reset.

### HTTP endpoints

| Route | What it does |
|---|---|
| `/` | dashboard page |
| `/status` | JSON with state, sensors, motor, counters, timer and event log |
| `/cmd?c=s` / `p` / `x` / `r` / `t` | start / stop / emergency stop / reset / relay test |

## Timing values

| Constant | Value | Meaning |
|---|---|---|
| TRANSIT_LIMIT | 5000 ms | max time from entry to exit |
| CLEAR_TIME | 800 ms | extra run after exit to push the bag off |
| ENTRY_CONFIRM | 80 ms | entry must stay blocked this long |
| EXIT_CONFIRM | 250 ms | exit must stay blocked this long |
| MIN_TRANSIT | 300 ms | exits sooner than this are ignored |
| GLITCH_WINDOW | 400 ms | false exit filter after hand leaves entry |

## Design

![Architecture](docs/architecture_esp32.png)

- State pattern: `IdleState`, `ReadyState`, `ConveyingState`, `ClearingState`, `StuckState` with a `Conveyor` context
- Quality evaluated against ISO/IEC 25010:2023 (functional suitability, reliability, safety, usability)

![Stuck alarm](docs/dash_stuck.png)
