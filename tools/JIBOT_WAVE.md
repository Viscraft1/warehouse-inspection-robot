# Jibot1 right-side wave

The controller uses the supplied STM32 factory protocol at 115200 baud.
It sends `$DST!`, turns servo 0 to PWM 1100 over 1800 ms, then alternates
servo 1 between PWM 1750 and 1250, 1000 ms per half-cycle. The cycle repeats
until Ctrl+C; SIGTERM and exceptions send `$DST!` before closing the port.
Motion requires a fresh `DIGUA_JIBOT_STOP_V1` ACK from patched firmware.

The supplied firmware's `$DST!` stops the current servo movement but does not
cancel its boot/wave state machine, which can issue further movement afterwards.
`jibot_stop_ack.patch` fixes this by cancelling both pending boot and wave stages
before stopping the servos, then acknowledging the stop on UART1. Apply it to
the supplied STM32 project, build in the project's existing toolchain, and flash
the arm before running this controller. Unpatched firmware is refused after
sending only stop commands. The patch also needs the new header declaration.
No original firmware source was changed and no firmware was flashed offline.

From the STM32 project root, check and apply the patch before using its usual
build/flash workflow:

```bash
git apply --check /path/to/jibot_stop_ack.patch
git apply /path/to/jibot_stop_ack.patch
```

On the X5, with the arm's USB serial adapter connected:

```bash
cd /root/digua
python3 tools/jibot_wave.py --list
python3 tools/jibot_wave.py --cycles 1
# After checking the first cycle's travel:
python3 tools/jibot_wave.py
```

`--port auto` requires exactly one USB adapter. If several are present, select
the arm's adapter explicitly using `--port /dev/ttyUSB0` (use its actual port).
The onboard `/dev/ttyS1` chassis port is rejected. The tool requires pyserial.

Offline verification, without a serial connection:

```bash
python3 -m unittest discover -s tools -p test_jibot_wave.py
python3 tools/jibot_wave.py --dry-run
```

The pulse positions follow the supplied firmware's wave routine; direction,
mechanical clearance and load have not yet been checked on the connected arm.
The script is not installed as an automatic startup service.
The patched project compiled with Keil ARMCC 5.06 update 5, with zero errors
and zero warnings. The generated image is `tools/firmware/Jibot1-32-stop-ack.hex`.
Flashing, USB identity and physical movement remain unverified because the
X5/arm connection is unavailable. A missing final ACK is an error;
USB disconnection prevents a host from guaranteeing a stop command arrived.
