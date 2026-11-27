# ESP32-S3 DC motor control

Standalone **ESP-IDF v5.4.3**, embedded C and FreeRTOS project for one DC motor
on an **OSOYOO Model-X**, controlled from a laptop over USB serial. Target:
**ESP32-S3-DevKitC-1 N32R16V** (32 MB octal flash, 16 MB octal PSRAM).
External RAM is not needed and is disabled. This is bench firmware, independent
of ROS and the Pi vision observation protocol. No Wi-Fi, PID speed regulation,
current sensing or robot integration is implemented.

## Wiring

The GPIO assignment below interprets your `15 16 17` reply in **ENA, IN1, IN2**
order. Change `main/motor_config.h` if necessary. GPIO numbers are chip GPIOs,
not physical header positions.

| ESP32 / connection | Model-X / encoder |
| --- | --- |
| GPIO **15** | **ENA**, channel A PWM enable |
| GPIO **16** | **IN1** |
| GPIO **17** | **IN2** |
| GPIO **4** | Encoder **A** |
| GPIO **5** | Encoder **B** |
| GND | Driver GND, encoder GND and motor supply negative |
| 3V3 | Encoder supply, if the actual encoder supports 3.3 V as specified |
| Motor leads | One channel A motor socket, labelled **K1 or K2** on Model-X |
| External motor supply | Driver motor-power input, set for this 6 V motor |
| Laptop USB cable | Board connector labelled **USB-to-UART / UART** |

K1/K2 share channel A controls; connect only the one motor. Leave channel B
unused and disable its enable input according to the board's actual wiring.
Disconnect any ENA-to-5V jumper/tie before connecting GPIO 15; never connect an
ESP32 output against a fixed 5 V enable. Add an approximately **10 kΩ pull-down
from ENA to GND**, and preferably IN1/IN2 pull-downs too, so the bridge remains
disabled while the ESP32 is resetting, unpowered or being flashed.

Use a common ground and a separate current-limited motor supply; do not power
the motor from ESP32 USB/3V3. Confirm the Model-X logic supply/regulator setup for
your board: L298 logic needs 5 V; its regulator may not provide that reliably
from a 6 V motor supply. Follow the board's regulator/jumper instructions if
providing separate regulated 5 V logic power, without tying two supplies together.
Do not connect the driver's 5 V rail to an ESP32 GPIO or 3V3 rail.

The supplied motor specification says **3.2 A stall current**. The L298 datasheet
rates a bridge for **2 A DC**, subject to thermal limits; the module's advertised
3 A peak is not a continuous rating. Stalling, abrupt reversal and active braking
can overload it. Use supply current limiting, start unloaded with the shaft/wheel
clear, and choose a higher-current driver for loads requiring the stall current.
The default **25% PWM does not limit current**. Account for L298 voltage drop;
do not raise supply voltage blindly to compensate. There is no software current
protection in this project.

ESP32 encoder inputs must stay at **3.3 V logic**. The encoder supply specification
does not by itself prove its output voltage/type. If powered at 5 V, use a suitable
level shifter for push-pull outputs, or confirmed open-collector outputs pulled
up to 3.3 V. Internal weak pull-ups are enabled; external pull-ups may be needed
for open-collector Hall signals and long/noisy cables.

The L298 specifies a 2.3 V minimum HIGH input, compatible with 3.3 V outputs for
the bare IC; verify the actual module's input circuitry. OSOYOO's page has an
inconsistent `>3.3 V` HIGH description, so confirm your module revision if the
inputs do not respond. Do not apply 5 V to ESP32 inputs to solve this.

## VS Code: build and flash

1. Install Espressif's **ESP-IDF** extension in VS Code and configure a native
   **v5.4.3** toolchain using its setup workflow. Use an IDF-supported Python
   environment; leave ROS/system Python unchanged.
2. Open **this `dc_motor_control` folder** as the VS Code workspace. Select target
   `esp32s3` and the USB-to-UART serial port. Open an **ESP-IDF Terminal**.
3. Keep motor power disconnected while building/flashing:

   ```bash
   idf.py set-target esp32s3
   idf.py build
   idf.py -p /dev/ttyUSB0 flash
   ```

   Replace `/dev/ttyUSB0` with your actual port (`COM5` on Windows, for example).
   `python -m serial.tools.list_ports` lists ports after installing pyserial.
   If flashing cannot connect, hold BOOT, tap RESET, release BOOT and retry.

`sdkconfig.defaults` selects **32 MB OPI flash at 80 MHz STR**, disables PSRAM,
and reserves UART0 for commands/telemetry at 115200 baud, GPIO43 TX / GPIO44 RX.
The native ESP32-S3 USB connector is not the application transport. No external
UART adapter is required when using the DevKit's onboard USB-to-UART bridge.
Confirm the module is the stated N32R16V before using these flash settings.
If an existing generated `sdkconfig` overrides defaults, review it with
`idf.py menuconfig`; defaults are only defaults, not forced overrides.

The project deliberately has no tracked `.vscode` settings: extension/toolchain
paths and serial-port selection belong to your local VS Code configuration.
Only one application may open the serial port: close IDF Monitor/other plotters
before starting the controller. OS port permissions must allow your user access.

## Laptop keyboard and plotter

In a normal laptop terminal (or a second VS Code terminal):

```bash
cd dc_motor_control  # omit if this folder is already your workspace root
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r tools/requirements.txt
python tools/keyboard_plotter.py --port /dev/ttyUSB0
```

Windows PowerShell uses `.venv\Scripts\Activate.ps1` and `--port COM5`.
Use a Python installation with a Matplotlib GUI backend (Tk or Qt). Run as a
desktop script, not a VS Code notebook/inline plotting cell. On Linux, a Tk
backend may require the matching distribution `python3-tk` package.

**Click inside the plot window to give it keyboard focus.**

| Key | Command |
| --- | --- |
| **W** or **F** | Forward |
| **S** or **R** | Backward/reverse |
| **Space** or **B** | Active brake |
| **Q**, **Esc**, close window | Send brake and quit |

**Commands latch:** pressing W starts continuous forward operation until a brake
or direction command. Releasing the key or changing window focus does not stop
the motor. The GUI repeats the selected command at 10 Hz. If the GUI freezes,
USB disconnects or commands cease, the firmware requests active braking after
**500 ms**, plus up to one 10 ms control period under normal scheduling.
Missing telemetry also clears the laptop's motion request; returning telemetry
does not resume motion automatically. A board restart detected by a timestamp
reset clears it too. Hardware failure or a stalled scheduler can prevent software
braking: use a physical motor-power disconnect for an emergency stop.

The three plots show signed x4 encoder counts, signed counts/s (or calibrated
RPM), and sampled A/B logic levels. A/B are sampled at **20 Hz**, not captured as
a logic analyzer trace; pulses between samples are still counted by PCNT.
The status shows the requested direction and last reported applied state, duty
and command-expiry flag. These report firmware output, not measured motor motion
or an acknowledgement from the driver. A brake state cannot guarantee the shaft
has stopped or hold stationary torque against an external load.

Test the UI without connecting hardware:

```bash
python tools/keyboard_plotter.py --demo
```

Demo mode opens no serial port, is labelled simulated, and does not validate the
hardware, firmware scheduling, current limits or reversal behavior.

## Encoder scale and direction

PCNT decodes **both edges of both A and B (x4)** and filters pulses shorter than
1 μs. Counts are signed and start at zero on reset. Positive sequence is
`00 → 10 → 11 → 01 → 00` (A leads B). If physical forward counts negative,
change `ENCODER_SIGN` to `-1`. If the motor rotates the wrong way for forward,
swap its two motor leads with power disconnected, then check encoder sign again.

Your specification lists `11 × 34.02 = 341.2 PPR`, but **11 × 34.02 = 374.22**.
It also does not establish whether the advertised PPR already includes x4
decoding. No assumed RPM scale is built in. With motor power disconnected,
rotate the output shaft through several complete turns, read the count change,
and divide its absolute value by turns. Use that measured **x4 output-shaft
counts per revolution**:

```bash
python tools/keyboard_plotter.py --port /dev/ttyUSB0 --counts-per-rev YOUR_MEASURED_VALUE
```

Replace `YOUR_MEASURED_VALUE` with a positive number. If 11 means complete
single-channel cycles per motor revolution and the ratio is truly 34.02,
the theoretical x4 scale would be `4 × 11 × 34.02 = 1496.88`; this is conditional,
not a confirmed value for your encoder. RPM is `counts/s × 60 / counts-per-rev`.

## Firmware tasks and serial interface

| Execution | Priority | Responsibility |
| --- | --- | --- |
| `serial_rx` task | 4 | Receive commands; overwrite a one-entry timestamped mailbox |
| `motor_control` task | 5 | 10 ms periodic control, command expiry, reversal interlock, encoder sampling |
| `telemetry` task | 2 | Send the latest 50 ms sample; serial writes cannot block motor control |
| PCNT peripheral/driver ISR | Hardware / ISR | x4 counting, overflow accumulation |

The FreeRTOS scheduler starts these from `app_main`. Mailboxes contain values,
not pointers to stack memory. Intermediate telemetry is replaced if transmission
falls behind. The hardware counter spans ±30000 with driver overflow compensation;
control sampling extends modular 32-bit readings into a signed 64-bit total.

Direction reversal inserts **200 ms of active braking** measured from the first
brake tick, without blocking the control task. An intervening brake command does not
bypass that interval. This fixed interval needs bench validation for your load;
it is not a speed-verified stop. ENA is disabled briefly while changing direction
inputs; forward/backward run at the configured 10 kHz, 25% duty. Startup keeps ENA
low through initialization, then enters active brake until a fresh move command.

| State | IN1 | IN2 | ENA |
| --- | --- | --- | --- |
| Forward | 1 | 0 | PWM |
| Backward | 0 | 1 | PWM |
| Active brake | 0 | 0 | Constant high |
| Initialization / input switching | 0 / changing | 0 / changing | Low (coast) |

Commands are **single ASCII bytes**, no newline required:
`w/f` forward, `s/r` backward, `b/space` brake (letters case-insensitive).
Unknown bytes/newlines do not refresh expiry. UART framing/buffer errors and
oversized input events clear pending input and request brake. This local bench
protocol has no authentication, sessions or end-to-end command-age check and
should not be used unchanged over network links.

Telemetry is newline-delimited ASCII CSV, at 20 Hz:

```text
D,1000000,250,1200.000,1,0,forward,25,0
```

Fields: `D,time_us,count,counts_per_second,A,B,mode,drive_duty_percent,timed_out`.
Time is ESP32 monotonic microseconds, not laptop time. `drive_duty_percent=0` in
brake means zero motion duty; ENA is actually held high to brake. Counts/s uses
actual elapsed ESP32 time over each telemetry interval. Boot ROM output may
precede CSV and is ignored by the plotter. Firmware logs/console are disabled
to avoid competing for UART0.

## Offline validation and hardware checks

From this folder, with host GCC and pytest installed:

```bash
gcc -std=c11 -Wall -Wextra -Werror -I main main/motor_logic.c tests/test_motor_logic.c -o /tmp/ppb_motor_logic_test
/tmp/ppb_motor_logic_test
python3 -m pytest -q tests
```

These check command expiry/reversal and host protocol/fault handling. A real
`idf.py build` is still required to verify firmware compilation against ESP-IDF.
Development checks on 2026-11-27 passed the host C checks with GCC/UndefinedBehaviorSanitizer
and all six Python tests, including simulated plot rendering and keyboard callbacks
using the noninteractive Agg backend. The renderer test skips if Matplotlib is
not installed. ESP-IDF was unavailable in that environment; neither firmware
compilation nor native GUI/hardware behavior was validated.
They do not validate electrical wiring or run an actuator. After building, the
remaining manual checks are: encoder counts by hand with motor power off, low
power/unloaded forward/backward, brake and reversal current, and stop on closing
the UI / unplugging USB. Measure stop latency and driver temperature. Never use
the motor's stall as a software test.

## References

- [OSOYOO Model-X interface and braking](https://osoyoo.com/2017/08/15/osoyoo-model-x-motor-driver-module/)
- [ST L298 datasheet: current, logic thresholds, bridge states](https://www.st.com/resource/en/datasheet/l298.pdf)
- [Espressif ESP32-S3 DevKit guide, including N32R16V variants](https://documentation.espressif.com/esp-dev-kits/en/latest/esp32s3/esp-dev-kits-en-master-esp32s3.pdf)
- [ESP-IDF v5.4.3 installation](https://docs.espressif.com/projects/esp-idf/en/v5.4.3/esp32s3/get-started/index.html)
- [ESP-IDF VS Code extension](https://docs.espressif.com/projects/vscode-esp-idf-extension/en/latest/)
- [PCNT driver](https://docs.espressif.com/projects/esp-idf/en/v5.4.3/esp32s3/api-reference/peripherals/pcnt.html)
- [LEDC PWM driver](https://docs.espressif.com/projects/esp-idf/en/v5.4.3/esp32s3/api-reference/peripherals/ledc.html)
