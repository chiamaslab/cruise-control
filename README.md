# ESP32 cruise control

The original cruise stalk in a **1996 Toyota Land Cruiser** uses an analog resistor ladder. The GM LS V8 fitted to the truck came with a digital engine computer roughly two decades newer. This bench prototype explores how to keep the Toyota controls with the newer engine.

The ESP32 reads the stalk position and measures vehicle speed from the Land Cruiser’s speed pulses. The [ESP-IDF firmware](cruise-control-idf/) uses a PID controller to adjust two analog outputs. The current design switches both accelerator pedal signals through a relay. [Future work](#keeping-the-pedal-connected) explores whether the engine computer can handle cruise control directly.

> [!WARNING]
> **Bench prototype only. Keep it disconnected from a vehicle.** The ESP-IDF code has no brake input handling or timeout for lost speed pulses. It derives both outputs from one command without checking that the two pedal sensors agree.

## How the pedal signals reach the engine computer

The pedal sends two voltages that represent **accelerator pedal position (APP)**. The proposed cruise board sits between the pedal and the engine computer (ECU). A single relay, **K1**, has two linked switches, one for each signal.

[![Pedal and relay schematic. In cruise mode K1 opens both blue pedal paths and connects the orange DAC outputs to the ECU. The ECU controls the throttle motor and receives throttle position feedback.](board%20design/pedal-signal-path.svg)](board%20design/pedal-signal-path.svg)

- **Manual, including Cancel.** K1 passes APP1 and APP2 directly to the ECU. The board's analog-to-digital converter (ADC) reads both signals in parallel.
- **Cruise engaged.** K1 disconnects both pedal signals from the ECU and selects outputs A and B from the board's digital-to-analog converter (DAC). The ESP32 still reads the pedal. It calculates both output voltages from a single command.

The ECU controls the throttle motor. The **throttle position sensor (TPS)** reports the throttle plate angle back to the ECU. K1 switches only the pedal signals, leaving that motor and sensor circuit separate.

The illustration shows the intended signal paths with cruise engaged. The [draft schematic](board%20design/Cruise-control_schematic003.png) shows K1 at rest and leaves the external harness, ADC connections, and coil driver incomplete. The illustration uses the DAC name from the [MCP4922 example](spi_mcp4922_hello_world/main/app_main.c). The draft labels IC2 as MCP9422.

## Keeping the pedal connected

Can the original Toyota stalk request **Set, Resume and Cancel** through a cruise interface supported by the GM engine computer? The goal is to leave both accelerator pedal position signals connected directly to the engine computer at all times, even if the ESP32 loses power. The engine computer would manage speed and throttle control.

The answer depends on the exact engine computer and its calibration. The donor year and engine variant are unconfirmed. The first research step is to identify the controller and check the manufacturer’s documentation for factory cruise support. Any proposal also needs an independent safety review of brake and cancel behavior, driver override, and the response to lost speed data or controller faults.

The current firmware does not implement this approach. The diagrams describe the relay-based bench prototype.

## How cruise control holds speed

Imagine pressing **Set** on a level road, then starting up a hill. The hill slows the vehicle, so the speed sensor sends fewer pulses per second. The ESP32 compares that reading with the saved target and adjusts the pedal request. Each new speed reading tells it how well the last adjustment worked. This is **negative feedback**.

[![Closed-loop cruise control schematic. A hill drops the measured frequency from 50 to 48 Hz. The controller responds to the 2 Hz error by increasing the pedal request. As speed recovers, the request stays higher to sustain the climb.](board%20design/speed-feedback.svg)](board%20design/speed-feedback.svg)

The **PID controller** combines three pieces of information.

| Term | What it measures | In the hill example |
| --- | --- | --- |
| **P** · Proportional | How far is speed from the target? | The 50 Hz target minus the 48 Hz reading gives a +2 Hz error. |
| **I** · Integral | How much error has accumulated over time? | A persistent shortfall builds up extra pedal demand. That extra demand can remain when speed recovers. |
| **D** · Derivative | How fast is measured speed changing? | Falling speed adds to the request. Rising speed reduces it, helping limit overshoot. |

The prototype's outputs are two voltages that represent accelerator pedal position. In the example, the engine computer interprets them as a request for more power. The dashed vehicle block and the curves illustrate an idealized response. For the force balance behind the example, see the [University of Michigan cruise control model](https://ctms.engin.umich.edu/CTMS/index.php?example=CruiseControl&section=SystemModeling).

## How the controller works

The ESP32 measures the time between speed pulses and tracks a target frequency in **hertz**. The power switch makes cruise control available. Pressing **Set** captures the current frequency and starts the PID loop.

[![Control flowchart showing the automatic PID path and the manual pedal path feeding a shared dual-channel DAC](board%20design/control-flow.svg)](board%20design/control-flow.svg)

The MCP3008 reads the stalk and both pedal sensors. Only the first sensor (APP1) supplies the manual command. The firmware logs the second (APP2) for diagnostics. In automatic mode, the PID loop can update every 100 ms while the stalk is released.

| Stalk input | Firmware behavior |
| --- | --- |
| Power | Toggles cruise availability and the dash indicator, then clears the target. |
| Set / Coast | Saves the current frequency and enables PID control. Each subsequent press lowers the target by 1 Hz. |
| Cancel | Returns to manual mode and retains the last target. |
| Resume / Accelerate | Restores a saved target. Each press while active raises it by 1 Hz. |

## Schematics and board layout

Select a drawing to open it at full resolution. The ESP32 schematic and board layout are unfinished. Several connections are missing, and the layout shows unrouted traces. See the [firmware notes](cruise-control-idf/README.md) for the pin assignments and the GPIO 4 conflict.

| ESP32 schematic · draft | Board layout · draft |
| :---: | :---: |
| [<img src="board%20design/Cruise-control_schematic003.png" width="400" alt="ESP32 controller drawing with ADC, DAC and signal relay">](board%20design/Cruise-control_schematic003.png) | [<img src="board%20design/cruise-control_board003.png" width="400" alt="Board showing the component footprints and unrouted connections">](board%20design/cruise-control_board003.png) |

### Stalk resistor-ladder decoder

This earlier circuit used comparators and logic gates to distinguish the stalk positions. The ESP32 version reads the [voltage levels](plots/ADC%20input%20cruise%20control%20stick.png) through the ADC and [decodes them in software](cruise-control-idf/README.md#decoding-the-stalk).

[![Resistor-ladder decoder schematic with LM324 stages, logic gates and a dual timer](board%20design/stalk-decoder.png)](board%20design/stalk-decoder.png)

## Build the ESP-IDF project

Use Python 3 and an activated ESP-IDF environment for the original ESP32. The project uses legacy APIs from the [ESP-IDF 4.1 development series](https://github.com/espressif/esp-idf/tree/30372f5a4ff2c0dfdaad95f544dc36bcdda30b75). The checked-in configuration selects a 1 kHz FreeRTOS tick.

From a fresh clone, run the following commands at the repository root.

```sh
python3 tools/prepare_pid.py
cd cruise-control-idf
idf.py build
```

The [setup script](tools/prepare_pid.py) downloads a pinned revision of [GeekFactory PID](https://github.com/geekfactory/PID/tree/8267af70018aabbba887f0f27ccf5d248002e063), verifies both files against their SHA-256 hashes, and adapts them for FreeRTOS and relay control. It keeps the library files local. Skip this step if you already have the adapted `main/pid.c` and `main/pid.h` in the firmware directory.

The controller and generated PID source have been compiled to ESP32 object files with the linked SDK headers and Xtensa GCC 8.2.0. A full firmware build and hardware operation remain unverified.

## Measurements and experiments

| Area | Files |
| --- | --- |
| Speed signal | [Oscilloscope captures](LandCruiser%20speed%20signal/) and [frequency analysis](data/analysis/speed-signal.xlsx) |
| Cruise stalk | [ADC trace](plots/ADC%20input%20cruise%20control%20stick.png) and [resistor ladder calculations](data/analysis/stalk-resistor-ladder.xlsx) |
| Pedal and throttle | [CSV measurements](data/), [pedal data](data/analysis/pedal-position.xlsx), [throttle data](data/analysis/throttle.xlsx), and [test plots](plots/) |
| Peripheral experiments | [Pulse capture](mcpwm_basic_config/), [MCP3008 input](spi_mcp3008_hello_world/), and [MCP4922 output](spi_mcp4922_hello_world/) |

The [earlier Arduino sketch](CruiseControl101-ESP32.ino) uses a different hardware setup with I²C DACs. Its pin assignments and [I²C notes](documents/i2c_address_data.txt) belong to that prototype.
