# ESP32 cruise control

An experimental cruise controller built around Toyota Land Cruiser speed pulses, a steering-column cruise stalk, and two accelerator pedal position signals. The [ESP-IDF firmware](cruise-control-idf/) measures pulse frequency and uses a PID controller to adjust a pair of analog outputs.

> [!WARNING]
> **Bench prototype only. Keep it disconnected from a vehicle.** The ESP-IDF code has no brake input handling or timeout for lost speed pulses. It derives both outputs from one command without checking that the two pedal sensors agree.

## How the controller works

The ESP32 measures the interval between rising edges with its MCPWM capture peripheral. A separate task reads the stalk and pedal through an MCP3008 ADC. The task uses the measured frequency in **hertz** as its speed input and target.

| Stalk input | Firmware behavior |
| --- | --- |
| Power | Toggles cruise availability and the dash indicator, then clears the target. |
| Set / Coast | Saves the current frequency and enables PID control. Each subsequent press lowers the target by 1 Hz. |
| Cancel | Returns to manual mode and retains the last target. |
| Resume / Accelerate | Restores a saved target. Each press while active raises it by 1 Hz. |

In manual mode the primary output follows the first pedal sensor. In automatic mode the PID loop selects the primary output. Both modes calculate the secondary output from the primary and write the pair to an MCP4922 DAC. See the [firmware notes](cruise-control-idf/README.md) for signal assignments and known limitations.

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

## Exploring the hardware and measurements

| Area | Files |
| --- | --- |
| Board design | [Draft schematic](board%20design/Cruise-control_schematic003.png) and [component layout](board%20design/cruise-control_board003.png) |
| Speed signal | [Oscilloscope captures](LandCruiser%20speed%20signal/) and [frequency analysis](data/analysis/speed-signal.xlsx) |
| Cruise stalk | [ADC trace](plots/ADC%20input%20cruise%20control%20stick.png) and [resistor ladder calculations](data/analysis/stalk-resistor-ladder.xlsx) |
| Pedal and throttle | [CSV measurements](data/), [pedal data](data/analysis/pedal-position.xlsx), [throttle data](data/analysis/throttle.xlsx), and [test plots](plots/) |
| Peripheral experiments | [Pulse capture](mcpwm_basic_config/), [MCP3008 input](spi_mcp3008_hello_world/), and [MCP4922 output](spi_mcp4922_hello_world/) |

The [earlier Arduino sketch](CruiseControl101-ESP32.ino) uses a different hardware setup with I²C DACs. Its pin assignments and [I²C notes](documents/i2c_address_data.txt) belong to that prototype.
