# ESP-IDF firmware

This directory builds the `cruise_controller` project for the original ESP32. Start with the [dependency and build instructions](../README.md#build-the-esp-idf-project). The application entry point is [`app_main()`](main/main.c).

> [!WARNING]
> Bench use only. The board drawings are incomplete, and the firmware has no brake input handling, stale-speed timeout, or independent pedal plausibility check.

## Reading the signals

The following assignments describe the source code. GPIO 4 has two conflicting roles. The capture task writes timing pulses to the same pin that the power switch uses as an input.

| Function | GPIO | Detail |
| --- | --- | --- |
| Speed pulses | 15 | MCPWM unit 0, capture channel 2, rising edges |
| Stalk power switch | 4 | Rising-edge interrupt |
| Timing marker | 4 | Also written by the capture task |
| Dash indicator | 2 | Tracks cruise availability |
| Relay | 25 | Tracks PID mode in the local PID port |
| SPI bus | 18, 19, 23 | Clock, MISO, MOSI respectively, mode 0 at 1 MHz |
| MCP3008 chip select | 5 | Channel 0 reads the stalk, channels 2 and 3 read the pedal |
| MCP4922 chip select | 32 | Outputs A and B carry the primary and derived commands |

## Decoding the stalk

The stalk uses a resistor ladder. In the [recorded trace](../plots/ADC%20input%20cruise%20control%20stick.png), the flat sections near 280, 500, 680, and 1023 correspond to four states. The task in `read_stick_buttons()` uses the following thresholds while cruise is enabled.

<img src="../plots/ADC%20input%20cruise%20control%20stick.png" width="320" alt="Stalk ADC readings stepping between four levels as different buttons are pressed">

| ADC reading | State |
| --- | --- |
| 901–1023 | Released. The PID loop can update when due. |
| 601–900 | Cancel |
| 432–600 | Set / Coast |
| 0–431 | Resume / Accelerate |

## Interpreting the console

The [configuration](sdkconfig) sets the console to 115200 baud. The control task prints the last computed frequency (`in`), primary command (`out`), target frequency (`setp`), raw stalk count (`v`), power state (`cstate`), and automatic mode (`pid`). A line with `cstate 1 pid 0` means cruise is available while the pedal still supplies the command.

The code calculates frequency from the most recent measured period. Before the first valid period, the calculation can divide by zero. If pulses stop, the last period can persist indefinitely.
