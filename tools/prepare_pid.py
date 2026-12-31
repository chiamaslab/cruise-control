"""Prepare the ESP32 port of GeekFactory PID in a fresh checkout."""

import hashlib
from pathlib import Path
import re
from urllib.request import urlopen


SOURCE = "https://raw.githubusercontent.com/geekfactory/PID/8267af70018aabbba887f0f27ccf5d248002e063"
SHA256 = {
    "PID.c": "b41eeb38ba3787ca045ca386e8198dc97574c28ee54693f114873fac2481fa4a",
    "PID.h": "0c18096586baa2da8d06ab09ecad36b9a1081d2f2d587053337635d633771b08",
}
DEST = Path(__file__).resolve().parents[1] / "cruise-control-idf" / "main"


def fetch(name):
    with urlopen(f"{SOURCE}/{name}", timeout=30) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != SHA256[name]:
        raise SystemExit(f"Unexpected content for {name}. No files written.")
    # Avoid a collision with the system process ID type.
    return re.sub(r"\bpid_t\b", "my_pid_t", data.decode("utf-8"))


def prepare():
    header, source = DEST / "pid.h", DEST / "pid.c"
    if header.exists() or source.exists():
        raise SystemExit("Found existing PID files. No files overwritten.")

    h = fetch("PID.h").replace('#include "Tick/Tick.h"', '#define GPIO_RELAY 25')
    c = fetch("PID.c").replace('#include "PID.h"', '''#include "pid.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#define TICK_SECOND 1000

static uint32_t tick_get(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}''')

    # The controller writes pedal outputs in manual mode. Don't schedule a PID
    # update over those values. The upstream void function also returns a value.
    c = c.replace("return false;", "return;")
    c = c.replace("return(tick_get()", "return pid->automode && (tick_get()")
    c = c.replace("pid->automode = true;",
                  "pid->automode = true;\n\t\tgpio_set_level(GPIO_RELAY, 1);")
    # Only switch the relay in pid_manual(), never in the constructor.
    manual = c.index("void pid_manual(")
    c = c[:manual] + c[manual:].replace("pid->automode = false;",
                                      "pid->automode = false;\n\tgpio_set_level(GPIO_RELAY, 0);")

    for path, contents in ((header, h), (source, c)):
        with path.open("x", encoding="utf-8") as output:
            output.write("/* Adapted for the ESP32 cruise control bench prototype. */\n")
            output.write(contents)
    print("Prepared local PID files in cruise-control-idf/main.")


if __name__ == "__main__":
    prepare()
