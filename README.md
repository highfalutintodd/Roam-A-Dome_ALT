# Roam-A-Dome_ALT

A ground-up modernization of the [Roam-a-Dome-Home](https://github.com/reeltwo/DomeControlFirmware)
dome automation firmware for R2-D2 and other astromech droids, rebuilt for tight
integration with the [WCB](https://github.com/greghulette/WCBClient) wireless mesh and
the [Sabé](https://github.com/highfalutintodd/Sabe) droid control system.

Huge thanks to Skelmir and the reeltwo project for the original Roam-a-Dome-Home —
the hardware, the sensor ring design, and the command language that made automated
dome movement accessible to the whole astromech community. This fork keeps that
command language fully intact and focuses on evolving the firmware underneath it.

## What it does

Roam-A-Dome sits between your droid control system (Shadow, Padawan, Stealth, Kyber,
Sabé, …) and your dome motor controller (Syren packet serial or PWM). Manual control
always passes straight through; when your sticks go idle, the firmware takes over with
automated behaviors — return to home, random seek, and scripted sequences — using a
position sensor ring to know exactly where the dome is pointing.

## What this rewrite improves

- **Native wireless control.** The controller joins the WCB ESP-NOW mesh as a
  first-class peer via [WCBClient](https://github.com/greghulette/WCBClient) — dome
  commands arrive over the air from Sabé or any WCB node, with the wired serial port
  retained as a hot fallback. Fleet-wide `?STOP` e-stop is honored instantly.
- **Follows the mesh when it changes channel.** If the mesh moves to another WiFi
  channel, the dome goes with it live, with no restart, and remembers the new channel
  once the dome is still. It only ever follows; it never starts a move.
- **Smarter position sensing.** Readings from the sensor ring pass through a
  validation pipeline — circular median filtering, physical-plausibility checks, and
  connection health monitoring — so the dome always acts on positions it can trust.
  A reading the motor could not physically have produced is rejected, and a dome that
  starts hunting around its target settles instead of swinging back and forth.
- **Noise-proof manual input.** The PWM stick input has to look like a real, steady
  R/C signal before it counts, so motor noise can't fake a stick movement and cancel
  a sequence.
- **Precise sequence timing.** A new non-blocking sequence engine with millisecond
  waits, inclusive random ranges (`:DPWR10,20`), and a new random-millisecond wait
  (`:DPWMR`), engineered so timing stays exact no matter what else is happening on
  the serial ports or the mesh.
- **Self-calibrating drive polarity — learned once, then frozen.** Which way the motor
  has to turn to make the position reading go up is *learned* by watching the dome move
  under manual control, then **locked in and remembered across reboots**, so the first
  move after power-up is right too. Crucially it is *not* silently re-learned while
  running — a mid-run flip is exactly how a closed-loop dome can turn sensor noise into
  a runaway, so re-learning happens only when you explicitly ask for it with
  `#DPDIRLEARN`.
- **Big-number position display.** On the display controller, dome position fills the
  screen in seven-segment digits, with an idle backlight timeout (`#DPLCDSLEEP`) so a
  parked droid isn't glowing all evening.
- **Modern toolchain.** ESP32 Arduino core 3.3.4, reproducible one-command builds via
  `arduino-cli` profiles, and a modular codebase whose core logic runs — and is
  tested — on your desktop, no droid required.
- **Full compatibility.** The `:DP` motion and `#DP` configuration command language,
  stored sequences (slots 0–100), and position reporting all work exactly as
  documented, so existing controllers, sequences, and the DroidNet command library
  keep working unchanged.

Every command, with ranges and defaults, is in [COMMANDS.md](COMMANDS.md). The
complete behavioral specification — including the handful of deliberate refinements
over the original — lives in [BEHAVIOR.md](BEHAVIOR.md).

## Repository layout

| Path | Contents |
|---|---|
| `RadFirmware/` | the v2 firmware (modular sources in `src/`, host tests in `test/native/`) |
| `SensorFirmware/` | hardened firmware for the **dome sensor ring's** own ESP32 — flash this to the *sensor* board, not the RaD controller. See [SensorFirmware/README.md](SensorFirmware/README.md) |
| `COMMANDS.md` | complete command reference — syntax, ranges, defaults |
| `BEHAVIOR.md` | the observable contract the firmware is built and tested against |
| `tools/` | `capture_config.py` — capture/replay controller settings over USB |
| `docs/BENCH-WCB-CLIENT-1-20.md` | bench card and results for 2.1.0 |
| `docs/reference/` | machine-readable command library used for conformance testing |
| `legacy/` | the original firmware, kept intact as reference ([docs](legacy/README.md)) |
| `Mounts/`, `images/` | sensor-ring mounting hardware (CAD/STL) and images from upstream |

## Hardware

This is firmware for the **Roam-A-Dome controller board** from the
[original project](https://github.com/reeltwo/DomeControlFirmware) — it does not
replace your motor controller or your sensor ring, it drives them. Two board
variants are supported, and they use different build profiles:

| Variant | MCU | Profile | Notes |
|---|---|---|---|
| Display controller | ESP32-**S3** (LilyGO T-Display-S3 style, 170×320 ST7789) | `rad-display` | big-number position screen; console is USB CDC, so the command serial port is UART0 |
| Compact controller | classic ESP32 | `rad-compact` | no screen, otherwise identical |

You also need:

- a **dome position sensor ring** feeding `#DP@<degrees>` lines at 57600 or 115200 baud
  (`#DPSENSORBAUD`) — this is what makes any of the automation possible. This repo
  ships a hardened build of the sensor ring's own firmware in
  [`SensorFirmware/`](SensorFirmware/README.md); flashing it (to the *sensor* board's
  ESP32, a separate MCU from the RaD controller) is strongly recommended — it removes
  the transient/stuck encoder misreads that otherwise make a closed-loop dome hunt or
  jerk. See [SensorFirmware/README.md](SensorFirmware/README.md) for why and how;
- a **motor controller** — Syren/Sabertooth on packet serial (default) or anything
  that takes an RC/PWM signal (`#DPPWMOUT1`);
- optionally a **WCB** mesh to talk to, if you want wireless control.

Exact pin assignments live in [`RadFirmware/pinmap.h`](RadFirmware/pinmap.h).

## Installing

**The easy way** — grab `rad-display-<version>.bin` or `rad-compact-<version>.bin`
from the [latest release](../../releases/latest) and flash it with
[esptool](https://github.com/espressif/esptool) (adjust the port for your machine):

```bash
esptool.py --port /dev/cu.usbmodem1101 write_flash 0x0 rad-display-2.1.0.bin
```

These are complete flash images — bootloader, partition table and firmware — so
they install cleanly on a bare board. **They also reset stored settings**, so
back yours up first if you have any worth keeping:

```bash
python3 tools/capture_config.py --port /dev/cu.usbmodem1101 --capture ./capture
```

That works against the original firmware too, which is the easy way to carry an
existing setup across. Once v2 is running, replay it:

```bash
python3 tools/capture_config.py --port /dev/cu.usbmodem1101 --replay ./capture/config.txt
```

Mesh passwords are deliberately never included in a capture — re-send
`#DPWCBPW<password>` followed by `#DPRESTART` yourself.

To upgrade later **without** disturbing your settings, build from source and use
`arduino-cli ... --upload`, which writes only the application partition and
leaves NVS alone. Settings saved by 2.0.0 carry over to 2.1.0 on their own. If
the firmware ever can't read what is stored, it falls back to defaults and says
`(fresh defaults)` in the boot banner.

**Upgrading from 2.0.0 with a mesh:** the dome no longer adds unknown devices to
its peer list by itself. It talks to WCBs 1 through `#DPWCBQTY` (default 3) plus
Sabé, so if you run more than three WCBs, set `#DPWCBQTY<n>` and then
`#DPRESTART`.

## Building from source

Install [arduino-cli](https://arduino.github.io/arduino-cli/), then:

```bash
cd RadFirmware && arduino-cli compile --profile rad-display
```

Profiles pin everything (ESP32 core 3.3.4, vendored WCB_Client) so builds are
reproducible. Swap in `--profile rad-compact` for the compact controller, and add
`--upload --port <your port>` to flash in one step.

## Testing

The parser, sequencer, motion controller, sensor validation, manual-input filter, and
circular math are plain C++ with no Arduino dependencies and run natively:

```bash
make -C RadFirmware/test/native test
```

## Quick start

1. Flash the firmware (see **Installing**), then open a serial monitor at 115200 baud.
2. Point the dome forward and set home: `#DPHOMEPOS`
3. Try a move: `:DPA90` — then `:DPA0` to come back.
4. Join the mesh: `#DPWCBPW<your mesh password>` then `#DPRESTART` (if you don't
   have three WCBs, set `#DPWCBQTY<n>` first)
5. Turn on idle dome motion: `#DPAUTO1` — deliberately **not** remembered across
   reboots, so the droid never powers up and starts moving on its own.

`#DPCONFIG` dumps every setting as replayable commands; `#DPSTATUS` and
`#DPSTATS` show what the firmware is seeing.

## Status

**Current release: [v2.1.0](../../releases/tag/v2.1.0)** (December 30, 2026).

Built in phases — each phase left the droid fully functional:

- [x] Phase 0 — behavioral spec, bench tooling
- [x] Phase 1 — build scaffold, transparent motor passthrough
- [x] Phase 2 — validated sensor pipeline
- [x] Phase 3 — motion controller and calibration
- [x] Phase 4 — sequence engine
- [x] Phase 5 — WCB mesh integration
- [x] Phase 6 — position display, docs

Field-verified on a live droid: manual passthrough, targeted moves, sequences,
idle automation, home seek, position reporting, mesh join and e-stop, and the
position display. The 2.1.0 bench run, on the display controller, added full-speed
sequences with the transmitter on and off, and following a mesh channel move there
and back ([results](docs/BENCH-WCB-CLIENT-1-20.md)).

Still to be exercised on-droid: on-device stored sequences (`#DPS<n>` / `:DPS<n>`)
and the digital output pins (`:DPT`/`:DPP`), both covered by host tests; a channel
move started by the WCBs themselves (needs WCB firmware 7.1 or newer); the dome's
search for a mesh it has lost; and the radio's automatic restart when the WCBs stop
answering. `#DPSETUP` auto-calibration, the VT100 joystick, the WiFi
web UI, the rotary menu system, and the SMQ droid remote are deliberately not
carried over — see [BEHAVIOR.md](BEHAVIOR.md) §4 and §8.

## Credits

- **Skelmir / [reeltwo](https://github.com/reeltwo)** — the original
  [Roam-a-Dome-Home firmware](https://github.com/reeltwo/DomeControlFirmware) and
  hardware this project builds on
- **[Greg Hulette](https://github.com/greghulette)** — the WCB ecosystem and the
  [WCBClient](https://github.com/greghulette/WCBClient) library
- The [Astromech.net](https://astromech.net) community

Licensed under the [LGPL-2.1](LICENSE), same as upstream.
