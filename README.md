# MagGrad QMC V1

STM32H743 MagGrad firmware for the QMC6309 magnetometer array and ICM42670 IMU board.
The firmware uses USB CDC runtime commands and binary frames for high-rate
streaming.

## Build and Flash

```sh
cmake -S . -B build/codex-arm-debug \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/codex-arm-debug

/opt/ST/STM32CubeCLT_1.21.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI \
  -c port=SWD mode=UR \
  -w build/codex-arm-debug/MagGrad_QMC_V1.elf \
  -v -rst
```

The checked `build/Debug` directory may contain a stale CMake cache from a
different host path. Use a fresh build directory when configuring on macOS.

## USB Runtime Control

The board boots into `IDLE`. It initializes MCU peripherals and USB CDC, then
waits for host commands terminated by CR/LF.

Supported commands:

```text
STATUS
INFO
CAPS
PROFILE AUTO|LOW_NOISE|STABLE
MODE IDLE
MODE CONT <sensors> [hz]
MODE TRIG <sensors>
MODE TRIG_AUTO <sensors> <hz>
RATE <hz>
TRIG
```

`<sensors>` values:

```text
QMC
MAG       alias for QMC
ICM
IMU       alias for ICM
ALL
```

Modes:

```text
IDLE       no sensor stream
CONT       continuous QMC mode, sequential readout at target rates
TRIG       broadcast QMC single-shot trigger, then sequential readout
TRIG_AUTO  timer-driven broadcast QMC trigger, then sequential readout
```

`CONT` and `TRIG_AUTO` both accept runtime rate control. `MODE CONT <sensors> [hz]`
sets the continuous output target; `MODE TRIG_AUTO <sensors> <hz>` sets the
automatic trigger rate. `RATE <hz>` updates the current `CONT` or `TRIG_AUTO`
mode. `TRIG_AUTO` accepts `1..500 Hz`; continuous mode accepts `1..1000 Hz`.

Examples:

```text
STATUS
MODE CONT ALL 200
MODE CONT QMC
MODE CONT ICM
MODE TRIG_AUTO QMC 100
PROFILE LOW_NOISE
RATE 200
TRIG
MODE IDLE
```

## LED Status

The LEDs are active-low on this board.

```text
IDLE       blue slow blink
CONT       green on
TRIG       blue on, short green activity flash on output
TRIG_AUTO  cyan on (green + blue)
ERR        red fast blink for about 2 seconds
```

## Binary Output

Startup and command responses are ASCII text. Sensor streams are binary frames:

```text
sync          u8[2]   0xA5 0x5A
version       u8      1
type          u8      0x21=QMC_ARRAY, 0x03=ICM, 0xE0=ERR, 0xF0=STATS
seq           u32le
tick_ms       u32le   HAL_GetTick()
payload_len   u16le
payload       bytes
crc16         u16le   CRC-16/CCITT-FALSE over version..payload
```

Payloads:

```text
QMC_ARRAY
  count u8
  bitmap u16le
  repeated count entries:
    sensor_id u8
    bus u8          1=I2C1, 2=I2C2
    mask u8         TCA9548 channel mask
    x i16le
    y i16le
    z i16le
    ok u8
    err u8

ICM
  ax i16le
  ay i16le
  az i16le
  gx i16le
  gy i16le
  gz i16le
  temp i16le

ERR
  source u8
  code u16le
  detail u32le

STATS
  qmc_frames u32le
  icm_frames u32le
  skipped u32le
  errors u32le
```

## Measured Rates

Measured on the connected board after switching I2C1/I2C2 timing to
`0x00200408`, enabling I2C GPIO pull-ups, and streaming binary frames.

```text
MODE CONT QMC             QMC_ARRAY 200 Hz
MODE CONT ICM             ICM       200 Hz
MODE CONT ALL             QMC_ARRAY 200 Hz + ICM 200 Hz
MODE TRIG_AUTO QMC 100    QMC_ARRAY 100 Hz
```

Final `MODE CONT ALL` validation:

```text
QMC_ARRAY stats rate: 200.0 Hz
ICM stats rate:       200.0 Hz
CRC errors:           0
seq jumps:            0
skipped/errors:       0/0
```

The QMC6309 driver is configured for 200 Hz ODR, so streaming the full QMC array
above 200 Hz would mainly reread old samples unless the sensor configuration is
changed.

## QMC Trigger Semantics

`CONT` and `TRIG` use different QMC paths.

In `CONT`, each QMC6309 stays in continuous mode. The firmware reads the 12
sensors sequentially through the TCA9548 multiplexers.

In `TRIG` and `TRIG_AUTO`, the firmware first opens TCA channels `1..6` on each
I2C bus and writes the QMC6309 single-shot mode command to address `0x7C`. This
broadcasts the trigger to the six same-address sensors behind each mux. The
firmware then waits 5 ms for conversion and reads the 12 sensors back
sequentially.

This is a near-synchronous trigger. It is not a strict hardware simultaneous
sample because I2C1 and I2C2 are still written sequentially and readback is
muxed.
