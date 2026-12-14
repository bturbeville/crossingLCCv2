# Crossing Gates: an LCC (OpenLCB) node

Firmware for an **Arduino Nano + MCP2515 CAN module** that runs a model-railroad
grade crossing on an LCC / OpenLCB layout bus: two servo-driven gate arms, two
crossing signals with alternately flashing lamps, and a bell output.

A detector, a logic node or JMRI sends one event to close the crossing and
another to open it. The node handles the rest:

1. **Warning:** the lamps start flashing and the bell rings.
2. **Lowering:** after 0.5 s the gates lower slowly (4 s).
3. **Closed:** the gates are down and the lamps keep flashing. Whether the bell keeps ringing depends on the bell mode.
4. **Raising:** on *Set Open*, the gates rise slowly (3 s).
5. **Open:** once the gates are fully up, the lamps and bell stop.

If another train arrives while the gates are rising, they go straight back down.
If the crossing is opened during the warning period, everything stops and the
gates never move.

```
OPEN --close--> WARNING --0.5 s--> LOWERING --done--> CLOSED
CLOSED / LOWERING --open--> RAISING --done--> OPEN
WARNING --open--> OPEN            (gates never moved)
RAISING --close--> LOWERING       (another train while the gates rise)
```

---

## Hardware

| Nano pin | Connects to | Notes |
|---|---|---|
| D2  | MCP2515 `INT` | |
| D10 | MCP2515 `CS`  | |
| D11 | MCP2515 `SI` (MOSI) | |
| D12 | MCP2515 `SO` (MISO) | |
| D13 | MCP2515 `SCK` | |
| D3  | Gate 1 servo signal | |
| D5  | Gate 2 servo signal | |
| A0  | Signal 1, lamp A | active-low |
| A1  | Signal 1, lamp B | active-low |
| A2  | Signal 2, lamp A | active-low |
| A3  | Signal 2, lamp B | active-low |
| A5  | Bell (driver or sound-module trigger) | active-low |

* The MCP2515 crystal is assumed to be **8 MHz**. If your module has a 16 MHz
  crystal, change `ACAN_FREQ` in [`src/Pins.h`](src/Pins.h). The bus runs at
  the LCC standard rate of 125 kbit/s.
* Lamp and bell outputs are **active-low** (the pin pulls low to turn the load
  on). If your drivers are active-high, swap `LAMP_ON`/`LAMP_OFF` and
  `BELL_ON`/`BELL_OFF` in `src/Pins.h`.
* Power the servos from a separate 5 V supply, not from the Nano's 5 V pin, and
  connect the two grounds together.
* A5 is the I2C clock pin, so I2C can't be used with this pin layout.

---

## Building and flashing

You need [PlatformIO](https://platformio.org/) (the VS Code extension or the CLI).

1. **Set a unique node ID** in [`src/Config.h`](src/Config.h). Every LCC node
   needs its own 6-byte ID from a range you own (free ranges are at
   <https://registry.openlcb.org/uniqueidranges>). Give each board a different
   last byte.
2. **First flash of a new board:** set `RESET_TO_FACTORY_DEFAULTS` to `1`, then
   flash:
   ```sh
   pio run -t upload
   ```
3. **Set it back to `0` and flash again.** If you leave it at `1`, the board
   erases all of its event IDs and settings every time it powers up.

| Command | What it does |
|---|---|
| `pio run` | Builds the release firmware |
| `pio run -t upload` | Builds and flashes the Nano |
| `pio run -e nano_debug -t upload` then `pio device monitor` | Builds a version that prints debug output to the serial monitor at 115200 baud |
| `pio test -e native` | Runs the unit tests on your PC (no board needed) |

If your Nano uses the old bootloader (uploads fail with `stk500_getsync`),
change `board` in `platformio.ini` to `nanoatmega328`.

---

## Configuring the node from JMRI

Open **LCC → Configure Nodes**, select *Crossing Gates*, and open its
configuration window.

**Crossing Gates (events)**

| Field | Purpose |
|---|---|
| Set Closed | Event that closes the crossing (e.g. from an approach detector) |
| Set Open   | Event that opens the crossing |

**Gate Arms**

| Field | Range | Default |
|---|---|---|
| Gate 1 Open Angle   | 0–180° | 0 |
| Gate 1 Closed Angle | 0–180° | 45 |
| Gate 2 Open Angle   | 0–180° | 0 |
| Gate 2 Closed Angle | 0–180° | 45 |

An open angle can be larger than the closed angle, which suits a servo mounted
the other way round. If the gates are at rest when you change an angle, they
move to the new angle immediately, so you can tune them live.

**Warning Devices**

| Field | Options | Default |
|---|---|---|
| Bell Mode | *Warning only*: the bell stops once the gates are down. *Continuous*: the bell rings until the gates start to rise. | Warning only |
| Flash Rate | 20–120 flashes per minute per lamp (real crossings use about 45–65) | 60 |

All settings take effect as soon as they are written; no reboot is needed.

### Changing the fixed timings

The warning time, gate travel times and servo settle time are compile-time
values in [`lib/Crossing/src/CrossingConfig.h`](lib/Crossing/src/CrossingConfig.h).
You can override them without editing code by adding build flags to the `nano`
section of `platformio.ini`:

```ini
build_flags = -DCROSSING_WARNING_MS=3000UL -DCROSSING_GATE_LOWER_MS=8000UL
```

| Macro | Default | Meaning |
|---|---|---|
| `CROSSING_WARNING_MS` | 500 | Lamps and bell run this long before the gates move |
| `CROSSING_GATE_LOWER_MS` | 4000 | Time for the gates to travel fully down |
| `CROSSING_GATE_RAISE_MS` | 3000 | Time for the gates to travel fully up |
| `CROSSING_SERVO_SETTLE_MS` | 500 | Servos keep receiving pulses this long after a move ends |
| `CROSSING_DETACH_WHEN_IDLE` | 1 | Stop the servo pulses at rest, which prevents jitter and hum. Set to 0 if your gates sag under load. |
| `CROSSING_GATE_STEPS` | 100 | Number of steps in one full gate movement |

---

## Project layout

```
src/
  main.cpp            OpenLCB glue: CDI, EEPROM layout, event table, callbacks,
                      and the layer that drives the real pins and servos
  Pins.h              pin assignments, output polarity, MCP2515 settings
  Config.h            node ID and factory-reset switch (edit for each board)
lib/Crossing/src/
  Crossing.h/.cpp     the crossing state machine, with no hardware code
  CrossingConfig.h    defaults, limits and timings
test/test_crossing/   unit tests for the state machine (run with pio test -e native)
.github/workflows/    CI: runs the tests and builds both firmware variants
```

The crossing logic (`crossing::Controller`) is kept separate from the
hardware. On each pass of `loop()`, the controller is given the current time
and any pending requests, and it reports what each output should be: lamps
on or off and which lamp is lit, bell on or off, the servo pulse width, and
whether the servos should be receiving pulses. `driveOutputs()` in `main.cpp`
then writes only the outputs that changed. Because the logic never touches a
pin, it can be tested on a PC, including millis() rollover, a slow loop and
requests that arrive partway through a sequence.

### EEPROM compatibility

The EEPROM layout (`MemStruct`) and the CDI are the same as in v0.3, so a
node already in service keeps its event IDs and settings when it is
reflashed with this version. If you add fields, add them **at the end** of
both `MemStruct` and the CDI, in the same order.

---

## Libraries

* [OpenLCB_Single_Thread](https://github.com/openlcb/OpenLCB_Single_Thread) ≥ 0.1.23 (the LCC protocol stack and its `ACan` MCP2515 driver)
* [ACAN2515](https://github.com/pierremolinaro/acan2515) ≥ 2.1.5
* [Servo](https://github.com/arduino-libraries/Servo) ≥ 1.3.0

PlatformIO downloads these automatically.

## License

GPL-3.0. See [LICENSE](LICENSE).
