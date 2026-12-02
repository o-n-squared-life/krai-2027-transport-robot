---
phase: 01-standalone-manual-drive
plan: '01'
subsystem: standalone-drive
provides: [bounded-command-feedback-codec, native-drive-tracer, inhibited-target-builds]
requirements-completed: []
---
# Wave 1: standalone native tracer and inhibited targets

`libraries/tr_uart/include/protocol.h` encodes command and measured feedback with fixed-size COBS, explicit little-endian fields and CRC-16/CCITT-FALSE. `libraries/tr_control/include/drive_app.h` projects a normalized body twist at one module and gates the native output callback. The fixture supplies synthetic qualification, not hardware calibration. The firmware entry points emit inhibited/unqualified traffic and select no actuator pins. Do not treat Wave 1 as a driveable robot or use the initial session identity as replay protection.

From repository root, PlatformIO 6.2.0: `pio run -e teensy_master -e stm32_module && pio test -e native --filter test_tracer` exited 0. Teensy 6.0.0: flash code/data/headers 11524/5064/9008 B; RAM1 variables 6176 B and RAM2 variables 12416 B. STM32 20.0.0: flash 10496/65536 B, RAM 1488/20480 B. Native 1.2.1: 3/3 passed (forward request and independent measurement, missing authority, malformed frame). Initial STM32 build rejected the abstract `HardwareSerial`; corrected to the installed core's concrete `Uart`.

No firmware commit, upload or physical test. The user approved inline recovery after executor timeout and the greenfield framing override. Wave 2 owns validated geometry/configuration, sequencing and liveness, bounded stream recovery and fault tests. Physical acceptance remains open.
