# HPECWake

EC wake, power-button and AC-replay helper for the **HP ProBook 4 G1i** (Arrow Lake-H, Core Ultra 7 255H) running macOS
Tahoe with OpenCore. In-house kext; written for this machine. Full machine setup:
https://github.com/bangmaple/HP-PROBOOK-4-G1i-HACKINTOSH

The proxy-device design (EC GPE on a Darwin-only device instead of the lid) follows the ECWK idea of
[Fromnowon/ThinkBook-14-G7-IAH-Hackintosh](https://github.com/Fromnowon/ThinkBook-14-G7-IAH-Hackintosh) (ThinkBookECWake).
The code here is our own.

## What it does and why

| Version | Feature | Why |
|---|---|---|
| 1.0.0 | Silent EC dark wakes; a full wake only when the lid is open or the power button was pressed. Needs `acpi/SSDT-HPECWAKE` (device `ECWK`, HID `HPEC0001`, owns EC GPE 0x6E). | With the GPE on the lid device, every battery/charger/thermal EC event woke the Mac as a lid open and lit the screen. |
| 1.1.0 | Replays the firmware's AC / power-limit path 6 s after boot (`debug.hpecwake.replay` 1/2/3, `hpecwake_replay`) | EC0._REG fails at boot (16-bit EC read before ECEnabler is live), so the AC SMI never ran and the GPU stayed at 100 MHz until a charger replug. |
| 1.1.1 | EC query command 0x84 | Was 0x80 (read). |
| 1.2.0 | Re-sleep after a battery-only dark wake (battery >= `hpecwake_minpct`, default 20 %); `-hpecnoresleep`, `debug.hpecwake.resleep` | The EC woke the Mac about every 270 s for each 1 % battery notify. |
| 1.2.1 | Replays EC events after wake (`-hpecnoqreplay`) | Events that arrived during sleep were lost. |
| 1.2.2 | Busy-service recorder (`debug.hpecwake.busy`, `-hpecnobusy`) | Dark wakes lasted 45 s while powerd waited on IOKit enumeration. |
| 1.2.3 | Opt-in battery trip point `hpecbtp=N` (`_BTP`) | |
| 1.2.4 | **IOPlatformPowerButtonState provider** (EC0.VBPS bit 0), `debug.hpecwake.buttons` | AppleACPIButton polls this provider every 10 ms after a power-key notify. With no provider it sent key up after 25 ms, and loginwindow ignores presses under 0.35 s, so the power key never slept the Mac. User-confirmed fixed. |

No `mp_rendezvous` / `mp_cpus_call`. The EC fields it reads (VBPS etc.) are in the HP firmware DSDT; no patched DSDT
is used.

## Boot-args

None required. Opt-out / opt-in: `-hpecnoresleep -hpecnoqreplay -hpecnobusy -hpecnosleepgate hpecwake_minpct=N
hpecwake_replay=N hpecbtp=N`. Sysctls under `debug.hpecwake`: `status replay buttons busy resleep`.

## Build

```sh
MAC_KERNEL_SDK=/path/to/MacKernelSDK OUT_DIR=out bash build.sh   # or: bash build.sh --fetch-sdk
shasum -a 256 out/HPECWake.kext/Contents/MacOS/HPECWake
```

Command Line Tools only. With MacKernelSDK `3f75008` (also `a2ba595`) the build is byte-identical to the installed binary:

| Build | sha256 (Contents/MacOS/HPECWake) |
|---|---|
| 1.2.4 (installed) | `55d1986980bbb1680d776c5a616c97b97b0486933ffc75e5dc87541b24c76591` |

`acpi/SSDT-HPECWAKE.dsl` is the source; `acpi/make_aml.py` assembles the same AML without iasl.

## License

No license has been chosen yet; all rights reserved by the repository owner until one is added.
