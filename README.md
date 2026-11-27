# Drone Tracking and Telemetry

![Project overview showing sensor inputs, the STM32 running Zephyr, serial telemetry, and internal flash logging](assets/telemetry-readme-banner.png)

**University project — Embedded Platforms and Communications for IoT**

Group Members:

- Mostafa Abd Al Kader
- Cristian Dorhoi Munteanu

A Zephyr RTOS application for the **NUCLEO-WL55JC**. It reads an MPU6050 IMU,
a GPS module, an LDR light sensor, and a Si7021 temperature/humidity sensor.
It estimates orientation, calculates local GPS position and velocity, reports
measurements through the ST-LINK serial port, and indicates the operating mode
or tracker state using a common-anode RGB LED.

This is a monitoring and telemetry project. It does not control drone motors.
The current hardware still has intermittent sensor faults under investigation;
see [Known limitations](#known-limitations).

## Contents

- [Hardware and wiring](#hardware-and-wiring)
- [Operating modes](#operating-modes)
- [State machines and RGB indicators](#state-machines-and-rgb-indicators)
  - [ADVANCED mode state machine](#advanced-mode-state-machine)
- [Serial monitoring](#serial-monitoring)
- [Internal Flash data logging](#internal-flash-data-logging)
- [Simulator serial frames](#simulator-serial-frames)
- [Sampling and reporting rates](#sampling-and-reporting-rates)
- [Memory usage](#memory-usage)
- [Software structure](#software-structure)
- [Build and flash](#build-and-flash)
- [Demonstration checklist](#demonstration-checklist)
- [Known limitations](#known-limitations)

## Hardware and wiring

The MPU6050 and Si7021 share **I2C2 at 100 kHz**. Connect their SDA lines
together and their SCL lines together. Both modules need the same ground as
the STM32.

| Device / signal | Board connection | MCU pin / interface |
| --- | --- | --- |
| MPU6050 VCC / GND | 3.3 V / GND | I2C address `0x68` |
| Si7021 VCC / GND | 3.3 V / GND | I2C address `0x40` |
| Shared SDA | D14 | PA11 / I2C2 SDA |
| Shared SCL | D15 | PA12 / I2C2 SCL |
| LDR signal, S | A0 | PB1 / ADC1 channel 5 |
| LDR middle pin | 3.3 V | Module supply |
| LDR minus pin | GND | Ground |
| GPS VIN / GND | 5 V / GND | GPS breakout supply |
| GPS TX | D0, STM32 RX | PB7 / USART1 RX |
| GPS RX | D1, STM32 TX | PB6 / USART1 TX |
| RGB common anode | 3.3 V | Common positive pin |
| RGB red cathode | D4 through its own resistor | PB5 |
| RGB green cathode | D5 through its own resistor | PB8 |
| RGB blue cathode | D6 through its own resistor | PB10 |
| User button B1 | Onboard button | PA0 / `sw0` |
| User button B2 | Onboard button | PA1 / `sw1` |
| User button B3 | Onboard button | PC6 / `sw2` |

The RGB outputs are **active-low**: a low GPIO level turns a channel on, and
a high level turns it off. Use a separate current-limiting resistor for each
colour. Our initial wiring used 470 ohms per channel; actual colour balance
must be checked on the assembled circuit.

Keep the LDR signal between 0 V and 3.3 V. An unconnected ADC input can float
and still produce numbers. Power the circuit off before changing module
power or shared I2C wiring. Removing only a sensor's supply while leaving
its signal wires connected is not our recovery-test procedure.

## Operating modes

The application starts in **TEST**. Outside ADVANCED, each debounced press of
**B1** advances:

```text
TEST -> NORMAL -> SIMU -> TEST
```

| Mode | Serial output | Interval | RGB indication |
| --- | --- | --- | --- |
| TEST | Human-readable sensor report | Every 2 seconds | Blue |
| NORMAL | Human-readable sensor report | Every 5 seconds | Tracker-state colour |
| NORMAL | Mean, minimum, maximum and sample count | Every 30 seconds | Tracker-state colour |
| SIMU | Fixed-width simulator frames | Every 100 ms / 10 Hz | Purple |
| ADVANCED | Browse and delete stored records | On button press | Blue |

B1, B2, and B3 use GPIO interrupts on both edges with a 40 ms debounce time.
See the [ADVANCED mode state machine](#advanced-mode-state-machine) for the
record browser controls.
Mode changes do not restart sensor acquisition, reset IMU angles, or choose a
new GPS origin. Entering NORMAL starts a fresh statistics window; leaving
NORMAL discards its unfinished window.

The **mode** selects how information is presented. The **tracker state**
describes the estimated condition: `IDLE`, `FLYING`, or `PROBLEM`. State
detection continues in every mode, while TEST, SIMU, and ADVANCED use their
own LED colours.

## State machines and RGB indicators

### Tracker-state machine

[![Drone status state machine](assets/Drone%20Status%20State%20Machine.png)](assets/Drone%20Status%20State%20Machine.png)

Implemented in [Drone_Status.c](src/Management/Drone_Status.c). The current
movement condition is either:

```text
abs(acceleration magnitude - 9.80665) > 1.5 m/s2
OR
angular velocity magnitude > 5 degrees/s
```

Magnitude combines the three axes: `sqrt(x*x + y*y + z*z)`.
Gravity is included in the acceleration reading, so a stationary IMU should
have a magnitude near 9.81 m/s2, not zero.

| Requested transition | Continuous confirmation needed |
| --- | --- |
| Enter FLYING | 1 second of movement with acceptable readings |
| Enter PROBLEM | 2 seconds of detected sensor problems |
| Enter IDLE | 3 seconds of no detected movement with acceptable readings |
| Recover from PROBLEM to FLYING | 2 seconds of acceptable readings and movement |
| Recover from PROBLEM to IDLE | 3 seconds of acceptable readings and no movement |

A changed condition restarts the confirmation timer. PROBLEM has priority
over movement. The implementation checks sensor return codes and non-finite
IMU values. Waiting for the first GPS sentence is excluded from PROBLEM, and
missing satellite fix alone does not trigger PROBLEM, as required by NM5.

FLYING is an IMU-motion estimate, not proof of airborne flight. Persistent
zero acceleration is a known validation gap described below.

### ADVANCED mode state machine

Open the serial terminal before entering ADVANCED. The browser prints `#LOG`
lines and shows the selected entry as `record X of Y`, with record 1 being the
oldest. Periodic reports and simulator frames pause while the browser is open.
For a long press, hold the button for at least one second, then release it.

```mermaid
stateDiagram-v2
    state "TEST, NORMAL, or SIMU" as PreviousMode
    PreviousMode --> ADVANCED: B2 press / remember current mode
    ADVANCED --> PreviousMode: B2 long release / restore remembered mode

    state ADVANCED {
        state HasRecords <<choice>>
        state "Browsing records" as Browsing
        state "No stored records" as Empty
        [*] --> HasRecords
        HasRecords --> Browsing: Records exist / show oldest
        HasRecords --> Empty: Log is empty
        Browsing --> Browsing: B2 short release / show older<br/>B3 press / show newer<br/>B1 long release / delete record, others remain
        Browsing --> Empty: B1 long release / delete last record
    }
```

- Navigation wraps in both directions. B2 from the oldest record shows the
  newest, and B3 from the newest shows the oldest.
- A short B1 press has no effect. After a successful deletion, the browser
  shows the next newer entry, or the newest remaining entry if the deleted one
  was last in the list.
- Use a separate B2 press to move back or exit after opening ADVANCED.
- With an empty log, navigation reports `#LOG No stored record at that position.`
  A long B1 press reports that there is no record to delete.

[Modes.c](src/Management/Modes/Modes.c) applies the button actions shown above.
[Buttons.c](src/Management/Modes/Buttons.c) supplies the debounced press and
release events.

### RGB output selection

[![RGB LED state machine](assets/RGB%20Led%20State%20Machine.png)](assets/RGB%20Led%20State%20Machine.png)

The RGB diagram is a decision flow: choose the mode first, then use the
tracker state when the mode is NORMAL. It does not require a separate RGB
thread. [Modes.c](src/Management/Modes/Modes.c) chooses the colour and
[RGB_LED.c](src/Output/RGB_LED.c) drives the active-low channels.

| Operating mode | Tracker state | Colour | Channels on |
| --- | --- | --- | --- |
| TEST | Any state | Blue | Blue |
| NORMAL | IDLE | Green | Green |
| NORMAL | FLYING | Yellow | Red + green |
| NORMAL | PROBLEM | Red | Red |
| SIMU | Any state | Purple | Red + blue |
| ADVANCED | Any state | Blue | Blue |

### LED decision-table image

![RGB LED decision table by mode and tracker state](assets/RGB%20Led%20Decision%20Table.jpeg)

Unequal channel brightness can make commanded yellow look orange or red.
During diagnosis, compare the LED with the printed `Drone status`, rather
than deciding the state from the visible colour alone.

## Serial monitoring

### Port settings

Connect the board through its **ST-LINK USB virtual COM port**:

| Setting | Value |
| --- | --- |
| Baud rate | 115200 |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 |
| Flow control | None |

These are the PC telemetry settings. The GPS uses a separate USART1
connection at **9600 baud**; do not use 9600 for the ST-LINK monitor.

Use Python with `pyserial` installed. In an initialized Python environment:

```powershell
python -m serial.tools.list_ports
python -m serial.tools.miniterm COM3 115200 --raw
```

Replace `COM3` with the ST-LINK port shown on your computer. On our Windows
Zephyr virtual-environment setup, the equivalent command is:

```powershell
& "$env:USERPROFILE\zephyrproject\.venv\Scripts\python.exe" -m serial.tools.miniterm COM3 115200 --raw
```

Press **Ctrl+]** to exit miniterm. Only one program can own the COM port at
a time: close miniterm before opening the simulator, a second terminal,
or a diagnostic recorder. If no port appears, check the USB cable and
ST-LINK connection. If access is denied, check whether another program
already has the port open.

### Startup and calibration

Keep the IMU stationary during startup. The application waits one second,
then averages 250 gyro samples separated by 10 ms sleeps to estimate the
stationary offset. Allow about six seconds for startup before testing motion.

Successful startup prints messages such as:

```text
IMU initialized successfully
Keep the IMU still during calibration
IMU calibrated successfully
IMU processing started successfully
LDR initialized successfully
Temperature/Humidity initialized successfully
Hardware initialization completed.
```

If IMU initialization or calibration fails, the IMU processing thread is not
started. Changing operating mode does not retry that startup sequence.
TEST begins with blue even if a sensor error later makes the tracker PROBLEM.

### What the sensor report contains

[Serial_Monitoring.c](src/Monitoring/Serial_Monitoring.c) prints a copy of
the latest readings collected by the other threads. Printing does not take
another physical sensor sample.

| Report section | Values | Meaning / units |
| --- | --- | --- |
| Header | Mode, drone status | Presentation mode and estimated tracker state |
| GPS | Status | FIX ACQUIRED, NO FIX, or WAITING FOR DATA |
| GPS | Latitude, longitude | Decimal degrees when a fix is available |
| GPS | Altitude | Metres from the GPS GGA sentence |
| GPS | Satellites, UTC | Satellite count and receiver time of day |
| Local position | X, Y, Z | Metres: East, North, Up relative to the first valid fix |
| Velocity | VX, VY, VZ | m/s, estimated from successive local GPS positions |
| IMU acceleration | X, Y, Z | m/s2, including gravity |
| IMU angular velocity | X, Y, Z | Degrees/s after subtracting calibrated gyro offsets |
| IMU orientation | Roll, pitch, yaw | Degrees relative to startup, from gyro integration |
| LDR | ADC raw | Unmodified 12-bit ADC count, 0–4095 |
| LDR | Voltage | Millivolts |
| LDR | Light | Calibrated relative percentage, 0–100% |
| Environment | Temperature | Degrees Celsius |
| Environment | Humidity | Relative humidity, % |

Local position and velocity come from **GPS**, not double integration of
IMU acceleration. The first valid GPS fix becomes the origin. Losing and
regaining a reported fix preserves that origin; velocity restarts at zero
on the first recovered fix.

The angle calculation is a simple integration of each gyro axis using actual
elapsed time. It has no complementary filter or magnetometer correction, so
it can drift and yaw is not an absolute compass heading.

The following is an **illustrative report**, not a captured validation run.
Separators and blank lines are shortened here:

```text
Mode: NORMAL | Drone status: IDLE

             GPS STATUS
  STATUS:       WAITING FOR DATA
  GPS module has not provided valid data
Local position/velocity: waiting for a valid GPS fix

[IMU]
Acceleration (m/s2):
X: 0.40 Y: 0.45 Z: 9.81
Angular velocity (deg/s):
X: 0.02 Y: -0.03 Z: 0.01
Orientation (degrees):
Roll: 0.10 Pitch: -0.05 Yaw: 0.02

[LDR]
ADC raw: 1535
Voltage: 1236 mV
Light: 94.3 %

[ENVIRONMENT]
Temperature: 24.50 C
Humidity: 55.00 %
```

### Thirty-second statistics in NORMAL

Every completed 30-second window prints **mean, minimum, maximum and valid
sample count** for five measurements:

- Light percentage.
- Temperature.
- Relative humidity.
- Acceleration magnitude.
- Angular velocity magnitude.

For example, one line has this format:

```text
Light: mean 65.20 % | min 60.10 | max 70.30 | samples 15
```

Samples are added when acquired, not each time their cached values are
printed. With no failures, a window normally contains about 15 LDR/TH
samples and about 1500 IMU samples. Actual counts depend on timing and read
success. If a measurement has no successful samples, its line says
`no valid samples`. A successful return code is not a complete physical
plausibility check; see the zero-acceleration issue below.

### Error messages and interpreting the output

| Message / observation | Interpretation |
| --- | --- |
| `[IMU] Reading error` | Latest IMU result is unavailable or has a negative return code |
| `[ENVIRONMENT] Reading error` | Latest temperature/humidity read failed |
| `[LDR] Reading error` | LDR reader returned an error |
| `NO FIX` | GPS sentences arrived, but there is no satellite fix |
| `WAITING FOR DATA` | No parsed GPS sentence has arrived since initialization |
| Blue LED with printed PROBLEM | Expected in TEST; mode colour overrides tracker colour |
| Purple LED with a problem flag | Expected in SIMU; inspect STATE and FLAGS |

Human-readable reports currently print generic read errors, not their exact
numeric codes. A short error or transition can occur between reports and
be missed by the terminal snapshot. A green LED or one successful report
does not prove every sensor acquisition succeeded.

Do not mix TEST/NORMAL text with simulator frames. The firmware selects
only one report format for the active mode.

### LDR calibration

The current defaults in [LDR.c](src/Drone_Hardware/LDR.c) use the median ADC
counts with the LDR covered and with a phone flashlight aimed at it from about
2–3 cm. The ADC uses a longer acquisition time to let the sensor voltage settle.

| Reference | Raw ADC count | Mapped percentage |
| --- | ---: | ---: |
| Covered / dark | 3982 | 0% |
| Phone-light reference | 3530 | 100% |

```text
light_percent = 100 * (dark_raw - measured_raw) / (dark_raw - bright_raw)
```

The result is limited to 0–100%. Equal endpoints are rejected to avoid
division by zero. `LDR_SetCalibration()` can supply new endpoints.
This implements the dark/bright calibration required by SR5. It is a
relative scale for this circuit and reference setup, not a lux measurement.
Recalibrate if the sensor circuit or reference lighting changes; normal
room lighting has no guaranteed percentage.

## Internal Flash data logging

While in NORMAL, the application stores one telemetry snapshot when the
30-second interval is due. On a fresh device, the first NORMAL cycle creates
the first record immediately. Each entry includes
system uptime in seconds, GPS UTC time-of-day when a valid sentence is
available, GPS fix and coordinates, local position, IMU orientation and
magnitude summaries, light, temperature, humidity, tracker state, and a mask
identifying unavailable measurements. The GPS parser does not retain the
calendar date, so records have uptime plus UTC time-of-day; uptime restarts at
zero after a reboot.

The ring keeps the newest 16 entries, or up to 8 minutes of continuous NORMAL
logging. The 30-second interval provides a useful history while keeping Flash
snapshot writes out of the 10 Hz SIMU path.
Data uses the board's 10 KiB storage partition at the end of the STM32WL55JC's
256 KiB internal Flash; the application image is limited to the first 246 KiB.
Zephyr NVS rotates erase sectors, uses write-completion metadata and data CRC,
and ignores incomplete writes after power loss. The ring overwrites old
records as it fills. NVS preserves the remaining records and their order across
resets, including after a deletion in [ADVANCED](#advanced-mode-state-machine).

## Simulator serial frames

SIMU uses the same ST-LINK port at 115200 8N1. It sends one ASCII frame every
100 ms, with no normal reports or statistics mixed in.
The current implementation uses a **221-byte frame including CRLF**.

```text
$SIMU1,SEQ,TMS,GF,SAT,LAT,LON,ALT,X,Y,Z,VX,VY,VZ,ROLL,PITCH,YAW,AX,AY,AZ,GX,GY,GZ,LIGHT,TEMP,HUM,STATE,FLAGS*CS\r\n
```

The `\r\n` above represents two actual bytes: carriage return followed by
line feed. Commas separate fields, but each field also has a fixed width.
Widths below exclude commas and the frame delimiters:

| Field | Width | Meaning / format |
| --- | ---: | --- |
| SEQ | 5 | Zero-padded sequence counter, wraps after 65535 |
| TMS | 10 | Zero-padded 32-bit system uptime in milliseconds; wraps eventually |
| GF | 1 | GPS fix flag: 0 or 1 |
| SAT | 2 | Satellite count |
| LAT | 10 | Signed latitude, six decimal places |
| LON | 11 | Signed longitude, six decimal places |
| ALT | 8 | Signed GPS altitude in metres, one decimal place |
| X, Y, Z | 8 each | Signed local positions in metres, two decimal places |
| VX, VY, VZ | 7 each | Signed velocities in m/s, two decimal places |
| ROLL, PITCH, YAW | 7 each | Signed angles in degrees, two decimal places |
| AX, AY, AZ | 7 each | Signed acceleration in m/s2, two decimal places |
| GX, GY, GZ | 7 each | Signed angular velocity in degrees/s, one decimal place |
| LIGHT | 5 | Relative light %, one decimal place |
| TEMP | 6 | Signed Celsius temperature, one decimal place |
| HUM | 5 | Relative humidity %, one decimal place |
| STATE | 8 | `IDLE____`, `FLYING__`, or `PROBLEM_` |
| FLAGS | 4 | Hexadecimal validity mask; bits can be combined |
| CS | 2 | Hexadecimal XOR checksum after `*` |

`CalculateChecksum()` XORs the ASCII bytes after `$` through the final FLAGS
digit. It excludes `$`, `*`, the checksum digits and CRLF. The transmitted
line is 216 bytes through FLAGS, followed by `*`, two checksum digits and
CRLF. The C buffer also reserves one extra byte for its terminating null.

Illustrative frame with a calculated checksum (the transmitted line also
ends with CRLF):

```text
$SIMU1,00042,0000012345,1,07,+40.399100,-003.666400,+00625.0,+0000.00,+0000.00,+0000.00,+000.00,+000.00,+000.00,+000.00,+000.00,+000.00,+000.40,+000.45,+009.81,+0000.0,+0000.0,+0000.0,066.0,+024.5,055.0,IDLE____,0000*29
```

### Validity flags

| Bit | Hex mask | Set when |
| --- | --- | --- |
| 0 | `0001` | IMU reader reports an error / unavailable result |
| 1 | `0002` | GPS data or local processing is unavailable, or there is no fix |
| 2 | `0004` | LDR reader reports an error |
| 3 | `0008` | Temperature/humidity reader reports an error |

`0000` means none of these conditions was reported. For example, `000A`
combines the GPS and TH flags. Flags and tracker state have different jobs:
GPS no-fix sets bit 1 without necessarily making the tracker PROBLEM.

Unavailable IMU values are sent as zeros with the IMU flag set. Unavailable
local GPS position/velocity is sent as zeros with the GPS flag set. TH fields
can retain the last successful cached measurements while the TH flag is set;
receivers must check flags instead of treating every numeric field as fresh.

Formatting widths are minimum widths in C. The code rejects frames whose
formatted length is not exactly 221 bytes, so an oversized value can suppress
a frame. Range handling is still a known limitation.

## Sampling and reporting rates

| Work | Current rate / period | Where it is selected |
| --- | --- | --- |
| IMU acquisition and angle processing | Target 50 Hz / 20 ms | `IMU_SAMPLE_RATE_HZ` in `IMU_Processing.c` |
| GPS UART input | 9600 baud. The UART interrupt wakes the parser when a line is ready or the buffer needs draining. | Overlay and `GPS.c` |
| New local GPS position/velocity | Once per new valid GGA update | `GPS_Processing.c`; receiver determines sentence rate |
| LDR and TH acquisition | Every 2 seconds | `SLOW_SENSOR_MS` in `Sensor_Data.c` |
| B1/B2/B3 button transitions | GPIO edge interrupts with 40 ms delayed debounce | `Buttons.c` |
| Main thread wakeups | Debounced buttons, new GPS data, tracker changes, or the next scheduled deadline | `Modes.c` |
| TEST reports | Every 2 seconds | `TEST_REPORT_MS` in `Modes.c` |
| NORMAL reports | Every 5 seconds | `NORMAL_REPORT_MS` in `Modes.c` |
| NORMAL statistics | Every 30 seconds | `ANALYSIS_WINDOW_SECONDS` in `Mean_Data_Analysis.c` |
| NORMAL flash log | Every 30 seconds | `LOG_INTERVAL_SECONDS` in [Flash_Log.c](<src/advanced mode/Flash_Log.c>) |
| SIMU frames | Every 100 ms | `SIMU_REPORT_MS` in `Modes.c` |

Acquisition and presentation rates are independent. A 10 Hz simulator frame
can repeat a cached TH or GPS value. Main sleeps until its next deadline;
sensor threads also sleep between acquisitions. Slow TH/LDR work runs in a
separate thread, and mutexes protect shared snapshots. No extra application
thread is dedicated only to the LED.

The current integer-millisecond IMU period is `1000 / rate`. Prefer rates
that divide 1000 exactly, such as 20, 25, or 50 Hz; arbitrary rates can be
rounded. Changing the acquisition frequency does not automatically change
the teacher's required presentation intervals.

The main thread sleeps between events and report, tracker confirmation, and
flash deadlines. Tracker checks reuse fresh IMU samples, so the main thread
can stay asleep while the tracker condition is stable. The GPS interrupt
buffers incoming bytes and lets the GPS thread do the parsing.

For a separate Stop 0 test build, append these CMake arguments after `--` in
the build command and use a separate build directory.

```text
-DEXTRA_CONF_FILE=confs/power_stop0.conf
-DEXTRA_DTC_OVERLAY_FILE=boards/nucleo_wl55jc_stop0.overlay
```

The optional configuration uses LPTIM1 for scheduled wakeups and configures
USART1 reception as a wake source. Check button wakeup, GPS reception, and
report timing on the board before using that build for current measurements.

## Memory usage

### Internal flash

The firmware and the space reserved for the **ADVANCED-mode telemetry log**
together account for **74.85 KiB of the STM32WL55JC's 256 KiB of internal flash
(29.24%)**. This non-volatile storage keeps saved telemetry available after a
reset or power cycle.

### RAM and thread stacks

GPS, IMU, and slow-sensor acquisition run in separate Zephyr threads so each
can collect data at its own rate while the main thread handles buttons and
serial reports. Each thread reserves stack space for local variables, function
calls, and CPU context. [Zephyr thread documentation](https://docs.zephyrproject.org/latest/kernel/services/threads/index.html#thread-stack-objects)

- **GPS (1,536 bytes).** The stack holds temporary NMEA message data and
  provides room for parsing and numeric conversion. We reduced the original
  2,048-byte budget after inspecting the compiled call path. The AcubeSAT
  project provides a reference point for STM32 NMEA processing. Its static
  analysis estimated 452 bytes for GPS reception and 348 bytes for GPS
  processing in separate FreeRTOS tasks. [AcubeSAT Memory Analysis Report, section 3.7](https://helit.org/mm/docList/public/AcubeSAT-OBC-G-006.pdf)
- **MPU6050 IMU (1,536 bytes).** The stack covers polling the driver, handling
  acceleration and gyroscope samples, and calculating orientation at a target
  rate of 50 Hz. Zephyr's optional MPU6050 interrupt-handling thread has a
  1,024-byte default, which provides a reference for the driver workload.
  [Zephyr MPU6050 driver configuration](https://raw.githubusercontent.com/zephyrproject-rtos/zephyr/main/drivers/sensor/tdk/mpu6050/Kconfig#L45-L50)
- **Light, temperature, and humidity (1,536 bytes).** These sensors share one
  stack because they are sampled every two seconds. The stack provides room
  for local readings and ADC and I²C driver calls. The Si7021 driver reads
  humidity and temperature in the calling thread. [Zephyr Si7021 driver](https://raw.githubusercontent.com/zephyrproject-rtos/zephyr/main/drivers/sensor/silabs/si7006/si7006.c#L86-L97)

The production build reserves **14,272 bytes of RAM (13.94 KiB out of 64 KiB,
or 21.78%)**, including application and kernel stacks, buffers, and other
program data. These figures come from the linked build. Peak stack use with
these budgets still needs to be measured on the board. [Zephyr Thread Analyzer](https://docs.zephyrproject.org/latest/services/debugging/thread-analyzer.html)

## Software structure

| Location | Responsibility |
| --- | --- |
| `src/main.c` | Startup, calibration, thread startup and main mode loop |
| `src/Drone_Hardware/` | GPS, IMU, LDR and TH acquisition |
| `src/Management/IMU_Processing.c` | IMU sampling thread and gyro integration |
| `src/Management/GPS_Processing.c` | Local East/North/Up coordinates and velocity |
| `src/Management/Drone_Status.c` | State conditions, priority and confirmation times |
| `src/Management/Modes/Modes.c` | Mode transitions, log browser controls, LED selection, and report scheduling |
| `src/Management/Modes/Buttons.c` | GPIO interrupts, debounce, and the button event queue |
| `src/Management/Modes/Sensor_Data.c` | Slow-sensor thread, latest readings, GPS updates, and tracker-state timing |
| `src/Management/Mean_Data_Analysis.c` | NORMAL-mode statistics |
| `src/advanced mode/Flash_Log.c` | NVS-backed internal-Flash ring and record display |
| `src/Monitoring/Serial_Monitoring.c` | TEST/NORMAL text output |
| `src/Monitoring/Data_sending.c` | SIMU fields, flags, formatting and checksum |
| `src/Output/RGB_LED.c` | Common-anode RGB channel control |
| `Include/` | Shared structures and function declarations |
| `boards/nucleo_wl55jc.overlay` | Pin assignments and peripheral configuration |
| `confs/prj_nucleo_wl55jc.conf` | Zephyr configuration |
| `assets/` | Three diagrams and the LED decision-table image |
| `src/Test/` | Local diagnostics and logs; ignored by Git |

`Include/Management/Modes.h` is the interface for starting and running the mode
loop. Sensor threads and reports exchange readings through
`Include/Management/Sensor_Data.h`.

## Build and flash

Run from the repository root in an initialized Zephyr environment with the
STM32 board support, toolchain and OpenOCD available:

```powershell
west build -b nucleo_wl55jc/stm32wl55xx -d build . -- `
  -DCONF_FILE=confs/prj_nucleo_wl55jc.conf `
  -DDTC_OVERLAY_FILE=boards/nucleo_wl55jc.overlay `
  -DUSER_CACHE_DIR="$PWD/.zephyr-cache"

west flash -d build --runner openocd
```

Use `west build -d build` for subsequent incremental builds. Builds used
during development ran with Zephyr 4.4.99 and Zephyr SDK 1.0.1.
Machine-specific Python, SDK and workspace paths must match the computer
being used; use the terminal commands above instead of assuming another
student's VS Code task paths are correct.

## Demonstration checklist

1. With power off, check the common ground, sensor supplies, shared I2C
   connections, LDR signal and the three RGB resistors.
2. Power on with the IMU stationary. Confirm successful calibration and
   blue TEST indication. Check sensor values, not just initialization messages.
3. Confirm TEST reports appear every two seconds. At rest, check acceleration
   magnitude near gravity and gyro rates near zero.
4. Press B1 once. Confirm NORMAL reports every five seconds and a statistics
   block after a full 30-second window.
5. Rotate smoothly above the configured movement threshold for over one
   second. Confirm printed FLYING and commanded yellow. Stop and confirm
   return to IDLE after three seconds of acceptable stationary readings.
6. For a missing-TH startup test, power off, disconnect only the TH module,
   then restart. TEST stays blue; NORMAL should report the environment error
   and PROBLEM/red. Power off before reconnecting. A successful restart
   afterwards tests recovery after restarting, not live reconnection.
7. Press B1 to enter SIMU. Confirm purple and frames at 100 ms. Close the
   serial terminal before opening the simulator. Check frame length, checksum,
   flags and sequence.
8. From SIMU, open the [ADVANCED browser](#advanced-mode-state-machine). Check
   that it shows the oldest record on entry, that browsing works in both
   directions, and that the SIMU frames resume after exiting.
9. After at least one NORMAL log entry exists, power-cycle the board, enter
   ADVANCED, and confirm the record remains. Exit and confirm TEST resumes.
   Record any failures instead of treating a later successful restart as proof
   of a permanent repair.

## Known limitations

- **Intermittent IMU and TH faults remain under investigation.** Some runs
  have valid stationary readings; others show TH read errors or IMU readings
  stuck at zero. A later successful diagnostic does not establish the cause
  or prove a permanent repair.
- **False FLYING with zero acceleration:** finite zeros pass the current
  validity check and differ strongly from gravity, so the movement rule can
  classify them as FLYING. Read success alone does not establish plausible
  data. The sensor fault and the missing persistent-data validation remain
  separate issues to resolve.
- **IMU startup and drift:** failed startup calibration prevents the IMU
  processing thread from starting; there is no automatic retry. Successful
  calibration does not eliminate gyro-integration drift.
- **GPS freshness:** the getter has no communication timeout and can keep
  returning cached data after GPS communication stops. A GPS disconnect is
  therefore not yet a reliable PROBLEM/recovery demonstration. Missing
  satellite fix alone remains excluded from PROBLEM.
- **Older Flash records:** records saved before the GPS UTC fix may contain
  malformed timestamps. The GPS parser checks the GGA checksum, but a valid
  sentence can still contain a noisy position fix.
- **SIMU range handling:** values exceeding their field widths can prevent
  frame transmission. Continuous-frame behaviour needs verification across
  error and out-of-range cases, as required by SM5.
- **Visible LED colour:** channel brightness/resistor differences can make
  yellow look red. The serial state and electrical colour command are needed
  to distinguish FLYING from a real PROBLEM during diagnosis.

The diagrams describe the design; the source and the limitations above
describe what the current implementation actually handles.

## README reference

The practical organization of this document follows the
[LED Exercise README](https://github.com/Rice201/LED_Exercise/blob/main/README.md).
The wiring, modes, serial fields and limitations here describe this drone
project, rather than the LED exercise's button or power-management behaviour.
