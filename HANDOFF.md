# Roam-A-Dome — "dome flip-out" fix: status & handoff

**Date:** 2026-08-18 · **Branch:** `fix/dome-polarity-flipout` (NOT merged, NOT pushed)
· **RaD fw:** `2.0.0` · **Working tree:** clean, everything committed.

## TL;DR

The dome "flipping out" (violent oscillation, hangs, stuck orange square) during
K-ARDS / auto-dome is **fixed**. It was three stacked causes: a runtime polarity
re-learn that inverted the control loop, a parked-hold regression I introduced,
and a genuinely noisy absolute encoder. All three are addressed and **confirmed**.

**RESOLVED (2026-08-19) — merged to `main`.** Field-confirmed: no flip-outs across
long K-ARDS/auto/manual sessions, positions landing within a few degrees. The work
below (branch `fix/dome-hunt-plausibility-guard`, now merged) fixed it in three
layers, each found from a real RaD `#DPDEBUG1` log: (1) a **motor-plausibility
guard** in `SensorRing` — reject a reported jump the actual commanded drive over the
elapsed time couldn't have produced, killing the 299/304 alias adoption even while
driving; (2) an **overshoot-limit-cycle deadband** in `MotionController` — when the
dome crosses the target twice (a hunt, not a single settling overshoot) widen the
arrival/stop band to `fudgeMax` (18°) and latch it, so the motor stops instead of
pumping the swing; (3) **accuracy tuning** — the widen triggers only on the *second*
crossing, so ordinary moves keep the tight ±5° `fudge` and full precision; only a
genuinely oscillating move trades accuracy for stability. Also added
`SensorFirmware/DomeSensorCharacterize` + `characterization/` — a measured map of the
ring showing it's a clean ~1° Gray-code encoder whose only fault is single-bit
glitches onto far valid codes (blocklisting impossible → plausibility guard is the
correct cure). RaD-side only; no sensor reflash needed for these fixes. Original
detail of the first recurrence below.

**RECURRENCE (2026-08-19) — new root cause, fix on branch `fix/dome-hunt-plausibility-guard`.**
A K-ARDS flip-out returned. Sabé log (`logs/sabe log K-ARDS flip out 8:19:26.txt`)
decoded: `:DPA323` is home-relative, so target was **203° absolute** and the dome
was already there. The real fault is a *control-loop noise chase*: the coarse arc
around 200° can't be resolved to the ±5° arrival window, and the stable 304/299
alias arrives in blocks long enough to be *confirmed as real motion* — so the
controller believed the dome jumped to 304°, drove hard, and shoved it off target
(~38 s hunt). The `kStableReads` debounce can't fix a *stable* alias, and doesn't
touch the controller's noise-chasing. Two-part RaD-side fix (no sensor reflash):
(1) **motor-plausibility guard** in `SensorRing` — reject a position jump the
*actual commanded drive* over the elapsed time couldn't have produced, even while
driving (a 100° jump in 60 ms is impossible), killing 304/299 permanently;
(2) **adaptive deadband** in `MotionController` — when reported position shows wide
spread but no net progress (noise, not travel), widen the stop-driving band toward
`fudgeMax` so it stops chasing and settles; clean arcs keep the tight `fudge`.
Simulated field scenario: motor effort 5962→165 (36×), never-arrives→arrives in
~260 ms at 202°. 62/62 host tests pass incl. an end-to-end replay with teeth;
firmware compiles. **NEXT: flash RaD, run K-ARDS, capture `#DPDEBUG1` log.** Also
under consideration: a sensor-characterization sketch to *measure* the ring's true
resolution/alias map instead of tuning to assumptions. Prior status below.

---

**CONFIRMED SOLID (2026-08-18).** Sensor was reflashed to `kStableReads=6`, then a
full K-ARDS + auto-dome + manual session was captured
(`logs/rad_log_8_18_26_8-17pm.txt`, 4382 telemetry samples). Analysis: `dir=1`
throughout with **zero polarity sign-flips across all 38 auto-drive episodes**
(each ramps monotonically into target); **all 39 target moves completed to idle**,
none hung; **zero ~299/304 aliases, zero phantom park-jumps**, longest clean-park
stretch 1031 samples at 1° spread; `sensor=OK` / `fault=NONE` on every sample. The
trailing `estop=1` is a clean operator E-stop at session end. Open loop CLOSED.
Merged to `main`.

## The system (two boards, two firmwares)

- **RaD board** (LilyGO T-Display-S3, ESP32-S3): runs `RadFirmware/` in this repo.
  Closed-loop dome positioning. Reads the sensor over serial (`#DP@<deg>` frames),
  drives the Syren motor, talks to the WCB mesh.
- **Sensor ring board** (plain ESP32): the Reeltwo Dome Sensor Ring — 9 IR
  sensors reading a printed **Mimir** absolute-encoder sticker → 9-bit code →
  `getDomeAngle()` lookup → angle. Firmware = `reeltwo/DomeSensorFirmware32`
  (LGPL-2.1). Our hardened copy is vendored at
  `SensorFirmware/DomeSensorFirmware32/`.

The two are independent MCUs on different USB ports. Mechanics are locked
(Hebel mount, high-quality Mimir sticker) — treat all remaining issues as
firmware, per the owner.

## Root causes & fixes (in causal order)

1. **Runtime polarity sign-flip → full-speed runaway.** `learnPolarity()` in
   `RadFirmware.ino` re-derived the wire→degrees sign at runtime from motion the
   sensor filter was already rejecting. Motor-current noise corrupted the sensor,
   the learner flipped the sign mid-hold, the position loop became POSITIVE
   feedback, and the dome bolted at 100% until the next flip. **Fix (commit
   `12221b5`):** polarity is now learned once and **frozen**; re-derivation only
   via the explicit **`#DPDIRLEARN`** command. `PolarityStore::clear()` added.
   BEHAVIOR.md **D14**.

2. **Parked-hold froze target moves mid-arrival (a regression I introduced).**
   To stop a parked dome from believing encoder misreads, I added a "parked-hold"
   to `SensorRing` that holds position when the motor is off. First version gated
   on `wire==0`, but a target move sits at `wire==0` while settling in the arrival
   arc → it froze `fPosition` at a value the flickering encoder never re-reported
   → arrival dwell never completed → move hung in `st=target` forever (K-ARDS
   never finished; the amber "moving" square stayed lit with the dome still).
   **Fix (commit `ed831c9`):** parked-hold is now gated on the **controller being
   idle** (`noteActive(manual || motion != idle)`), never during a move. Renamed
   `noteDrive`→`noteActive`. BEHAVIOR.md **D15/D16**.

3. **Genuinely noisy absolute encoder.** At certain arcs (notably ~195–210°) the
   9-bit code flickers between two valid codes ~15–20° apart, and occasionally
   emits a stable-but-wrong alias (~299/304). No control logic can settle at a
   target the encoder refuses to report, so the dome hunted. **Fix (commits
   `74462c6`, `d51d449`, `3e6d13d`):** `SensorFirmware/PositionDebounce.h` —
   debounce the **raw 9-bit code before decode** (getAngle() medians *after*
   decode, which can't undo a stuck code). Only emit an angle once the identical
   raw code holds for `kStableReads` reads AND is valid. This killed the flicker
   at the source; mounted test went from ~50 s of shaking to clean sweeps.

### Belt-and-suspenders on the RaD side (still active, correct)

- **Parked-hold** (idle-gated, above): once idle past a coast window, holds the
  last good position and rejects phantom jumps — protects against a parked dome
  reading a wrong angle for seconds and corrupting the next move's start.
- Existing `SensorRing` median-5 + rate gate + jump-confirm still run underneath.

## Current state / what's flashed

- **RaD:** flashed with everything through `ed831c9`. Working well.
- **Sensor:** flashed with the debounce at **`kStableReads=6`** (commit `966a70a`).
- **DONE:** the `kStableReads=6` reflash was completed and confirmed clean by the
  2026-08-18 run above. No open loop remains.

## THE OPEN ITEM — CLOSED (2026-08-18)

The sensor was reflashed to `kStableReads=6` and the confirming
`logs/rad_log_8_18_26_8-17pm.txt` run came back clean (no `~299/304` blips, no
wrong-direction `auto` kicks, `rej`/`jmp` flat at rest — ended 197/41 over the
whole session, all increments during motion). Nothing further to do.

If a residual alias ever reappears in a future run: bump `kStableReads` to **8**
(one-line change, `SensorFirmware/DomeSensorFirmware32/PositionDebounce.h`) and
reflash the sensor — OR implement **Option B** below to avoid touching the sensor
board again.

### Option B (not yet built) — RaD-side motor-plausibility guard

Add to `SensorRing` a check that rejects a confirmed position jump whose magnitude
exceeds what the motor could physically produce given how hard/long it has
actually been driving (a `200→304` jump while creeping at min-speed is impossible,
so discard it regardless of how "stable" the encoder claims). Makes the RaD immune
to residual encoder aliases with **no sensor reflash** — only the RaD is flashed.
More involved than the `kStableReads` bump; build only if the owner asks.

## Build & flash reference

Two different boards / two different ports — always `arduino-cli board list` first.

**RaD** (ESP32-S3 display board, native USB `/dev/cu.usbmodem…`):
```bash
cd "<repo>/RadFirmware" && arduino-cli compile --profile rad-display --upload --port /dev/cu.usbmodem1101
```
**Sensor** (plain ESP32, USB-serial `/dev/cu.usbserial…`):
```bash
cd "<repo>" && arduino-cli compile --fqbn esp32:esp32:esp32 --upload --port /dev/cu.usbserial-XXXX SensorFirmware/DomeSensorFirmware32
```
`compile --upload` writes only the app partition → both boards keep stored
settings (RaD keeps learned polarity; sensor keeps its baud). The global ReelTwo
(`~/Documents/Arduino/libraries/Reeltwo` 23.5.3) has a `DomeSensorRing.h`
byte-identical to upstream — confirmed safe; the owner's Uppity-project ReelTwo
mods do NOT touch the dome-sensor decode. Board target = plain ESP32 (repo `.auto`).

## Host tests

RaD core logic is host-testable (pure C++, no Arduino):
```bash
cd "<repo>/RadFirmware/test/native" && make test   # last run: 56 tests pass
```
Covers `SensorRing` (incl. parked-hold: reject-phantom, track-dither, reacquire,
`sensor_active_move_is_never_frozen`) and `MotionController`
(`motion_in_arc_jump_does_not_restart_dwell`).

## Key files

- `RadFirmware/RadFirmware.ino` — `learnPolarity()` (frozen), `#DPDIRLEARN` intercept
  in `handleCommandLine()`, `sSensor.noteActive(...)` call in `loop()`.
- `RadFirmware/src/SensorRing.h` — parked-hold (`noteActive`, `coastMs`, the
  idle-gated hold block), median/gate/jump logic.
- `RadFirmware/src/MotionController.h` — arrival dwell; in-arc-jump guard (~line 173).
- `RadFirmware/src/PolarityStore.{h,cpp}` — persisted sign + `clear()`.
- `SensorFirmware/DomeSensorFirmware32/` — vendored hardened sensor sketch
  (`.ino` = upstream + 4 tagged `RaD` edits, `PositionDebounce.h`, upstream `LICENSE`).
- `SensorFirmware/README.md` — sensor-side rationale + exact integration steps.
- `BEHAVIOR.md` — contract rows **D13–D16** describe the polarity + parked-hold behavior.
- `COMMANDS.md` — `#DPDIRLEARN` and the polarity-learning section.

## Gotchas

- **Branch merged to `main` and pushed (2026-08-18)** after the confirming run.
  `fix/dome-polarity-flipout` fast-forwarded into `main`.
- **iCloud "conflict copy" duplicates** (`Foo 2.cpp`) previously broke the
  `arduino-cli` link with multiple-definition errors. 45 were removed and
  `.gitignore` now ignores `* [0-9].*` / `* [0-9]/`. If the build ever fails with
  "multiple definition" again, `find . -name '* 2.*' -delete` (they regenerate if
  the repo keeps syncing in iCloud; real cure is a non-synced working copy).
- **Logs are git-ignored** (`logs/`). New capture logs stay local.
- **`#DPFUDGE`** stopgap (0–20, default 5): widening arrival tolerance lets the
  dome "arrive" despite flicker at the cost of accuracy. Not needed now that the
  sensor debounce works; mentioned only as a fallback.

## History (context, if digging)

Diagnosis was iterative across several field logs (some captured by a parallel
"Sabé review" session that first spotted the polarity-learner flip). The owner
updated the Sabé remote to a new version at the start, which was a red herring —
Sabé sent the correct K-ARDS commands (`#DPAUTO0` / `:DPA323` / `<CA1011>`); the
fault was entirely dome-side. `SensorRing.h` cites `DomeSensorFirmware32.ino` by
name — that's how the sensor firmware was identified and located on GitHub.

---

## 2026-08-20 — full-codebase review: 37 confirmed findings fixed

A max-effort review (12 finder angles + adversarial verification + gap sweep)
of the committed RadFirmware tree confirmed 37 defects; all are fixed, with 20
new host regression tests locking them in (84 total, all green; both build
profiles compile).

**Flash guidance:** only the **RaD board** needs reflashing — both profiles
changed. The **sensor ring is untouched** (comment-only edit; no reflash).
Stored settings survive the reflash: the blob migrates v3→v4 automatically
(wcbPassword grew to the WCB 39-char limit; `#DPFUDGEMAX` added).

Highlights, roughly by severity:

- **Hang/freeze class:** the armed plausibility guard at 0% drive could freeze
  tracking and hang a move in `target` forever with no fault. The watchdog now
  measures real progress (approach + dwell watermarks), runs inside the
  arrival arc, and faults instead of hanging; `#DPTIMEOUT0` now genuinely
  disables it instead of insta-faulting every move.
- **Safety:** `?STOP` now latches from console and command serial (was
  mesh-only); the e-stop latch releases only on a VALIDATED `:DP` motion
  command (garbage used to clear it); `:DPR` spin now respects
  `#DPMINSPEED`/`#DPMAXSPEED`.
- **Motor path:** passthrough no longer raw-forwards motor frames alongside
  RAD's own synthesized (inverted) stream; bulk dumps (`#DPCONFIG`/`#DPL`) no
  longer stall the loop and starve the Syren keepalive (TX buffering + yield
  hook that keeps the keepalive and sensor drain running).
- **Sensor guard:** new earned-coast drive model — plausibility decays over a
  coast tail earned by how long the drive was actually on. A real jog's
  coasting tail is tracked; a blip earns no tail, so the ~299/304 alias and
  ±35° wander stay rejected. Closes the old 2°/10° blind band between the
  parked-hold and the active-at-0% cap. `#DPSENSN1` requires a second
  agreeing sample again; warm-up counts as an accepted sample.
- **Deadband latch:** crossing detector no longer counts antipode flips,
  adopted jumps, or single outliers as oscillation; the latched arc is sized
  from the measured swing, clamped `[fudge, fudgeMax]`, never narrowing;
  `#DPFUDGEMAX` is a real setting (raise with `#DPMINSPEED` on heavy domes);
  homeMode accepts a wide-arrival rest instead of re-seeking forever.
- **Protocol:** `:DPAR/:DPDR/:DPRR/:DPHR` random forms implemented with
  legacy semantics (incl. the shifted speed args); `M` one-shot works;
  a new `:DP` line replaces the in-flight move; relative moves abort on a
  confirmed jump (`POSITION JUMP` fault, per §7); position reports are
  home-relative again (legacy client contract — K-ARDS/R2 Touch see the old
  values); mode chars report the engaged mode; motion faults reach Sabé as
  `&RAD,FAULT,<code>`; bare `#DPHOMEPOS` averages 1 s (D4); wait steps print
  `WAIT SECONDS/MILLIS` again.
- **Validation:** settings and sequence args are range-checked (baud, Syren
  addresses 128–135, negative speeds, slot/pin aliasing, PWM cross-field
  ordering); mesh RX takes full 199-char commands; wcbPassword no longer
  silently truncates.
- **Echo hygiene:** everything RAD emits now parses as a silent no-op if it
  echoes back over the mesh — `#DPCONFIG` uses `KEY=VALUE`, `#DPL` lists
  `#DPS<n>=:<body>` (capture_config.py replays both by stripping the first
  '='), and the parser drops all `=`-forms quietly. A `#DPL` echo used to
  silently RE-STORE every slot to NVS.
- **Hygiene:** `#DPAUTO`/`#DPHOME` toggles are RAM-only (no flash wear), dead
  code removed, tuning defaults have one source (RadSettings), duplicated
  constants unified, stray iCloud "Makefile 2" duplicates removed,
  `#DPAUTOSAFETY` documented as compat-only (v2 always requires a valid
  sensor), `#DPAUTORESTART`/`#DPTARGETMIN/MAX` actually implemented.

### Alias-defense ownership (rule going forward)

**The stable-alias class belongs to the RaD-side motor-plausibility guard,
not the sensor debounce.** Raw-code debouncing structurally cannot tell a
stable wrong code from a parked dome — only drive-awareness can — so do not
raise `kStableReads` past 6 chasing aliases; the sensor layer owns
transition/flicker rejection at its latency-optimal setting, and RaD owns
stable lies. (The old "go to 8 if a stray one gets by" escalation is retired;
see PositionDebounce.h.)

---

## 2026-08-20 (evening) — first bench run findings: two live bugs, both fixed

Bench log (auto-dome on, dome remote OFF) showed two distinct failures:

**1. Phantom manual input cancelled sequences / silently killed moves.**
"SEQUENCE CANCELLED (manual override)" fired with no transmitter powered, and
several direct moves stopped short with no fault (first move of the session:
tgt 216, silently stopped at ~231). Every event coincided with full-speed
motor activity: the PWM input pin (#DPPWMIN1, no receiver powered) floats and
picks up motor noise, and ONE plausible-width pulse was believed and held for
the whole 100 ms staleness window → `manualActive` → rung 2 cancels.
**Fix:** PwmIO now requires a pulse TRAIN — ≥3 consecutive plausible pulses at
RC cadence (≤40 ms apart) — before the input reads as stick; lone blips are
neutral. The glue also prints a rate-limited `[MAN] manual input engaged: N%
(PWM|Syren serial)` on the rising edge so any future cancel names its culprit.
(Config-level escape hatch if no PWM source is ever connected: `#DPPWMIN0`.)

**2. The boot flip-out: alias-anchored blind driving.** The user saw the dome
flip out before the monitor came up (auto-dome enabled); the monitor reset
gave a clean boot, but the same mechanism replayed mid-log at tgt=274: the
tracker sat pinned on the stable ~299 alias while driving −15 for ~3 s
(rej +106) and the dome physically rotated far off blind. Root cause: the
alias re-anchors the tracker every few frames (a stationary re-accept of 299
reset the fail-open streak), so "adopt reality after N rejects" never fired —
reality was rejected between alias resends indefinitely. The dome parks in
the 195–210 trap arc after shows, so warm-up can seed the alias at power-on
and the first auto move drives off a ~100°-wrong anchor: the flip-out.
**Fix (SensorRing):** stationary re-accepts no longer reset the fail-open
streak (it now counts rejects since the position last TRULY moved), and the
fail-open's plausibility window spans the whole streak instead of the
constantly-resetting pending window. Driven blind-tracking is now bounded to
roughly the time the commanded drive needs to plausibly cover the discrepancy
(~1 s at 30%), with the no-progress watchdog (5 s → TIMEOUT) as backstop.
The undriven defenses are unchanged: alias/wander still held out at 0% drive
(all prior guard tests green; new regression:
`sensor_alias_anchor_cannot_freeze_driven_tracking`).

**Next bench run, watch for:** `[MAN]` lines (should only appear when a real
transmitter is on), no more silent move kills, and any alias episode
recovering in ~1 s with a `jmp` increment instead of a multi-second blind
drive. 85 host tests green; both profiles compile. RaD reflash only.

## 2026-08-20 (late evening) — second bench run: the parked-lie move-start hole

Second serial capture, two halves: transmitter OFF, then transmitter ON (user
touched nothing either time). Three firmware findings, all fixed; one
configuration finding for the operator.

**1. The real remaining bug: a parked lie could seed the next move's anchor.**
Signature in both halves: dome parks near ~204 → `rej` climbs ~1/s forever
(the ring latched a trap-arc alias at rest; every 1 Hz heartbeat correctly
rejected by the parked-hold) → an automation/sequence move starts → the very
first [DBG] line of the move shows `pos=60` (≈144° teleport, `jmp` frozen) →
the controller drives the wrong way with a rejection storm (rej +100 over a
few seconds) until the believed position happens to wrap back within range.
Root cause (SensorRing main gate): the armed motor-plausibility cap scaled
kinematic reach over `dt = now − fLastAcceptMs` by the CURRENT drive. After a
parked no-accept stretch dt hits the 10 s cap, so the moment drive rises the
cap is ~180° and the first lie frame walks in as *ordinary motion* — no jump
flag, no replan, `jmp` never ticks. (The "recovery" seconds later was the
same hole re-admitting reality, not the fail-open.) **Fix:** the cap now goes
through `allowanceOver()`, which clamps the window to when the drive actually
ROSE (+ coast) — the rule the confirm/fail-open paths already used. The lie
is rejected at move start; tracking re-locks on the real code stream within
~3 frames. Regression: `sensor_parked_lie_cannot_seed_move_start`.
Trade-off, documented: a dome hand-rotated far while parked no longer
re-locks on the first frame of the next move; it re-locks via the
confirm/fail-open windows as the drive persists (bounded), or on re-warm-up.

**2. TIMEOUT with the dome ON target.** `tgt=205` rested at 210 (in-arc),
motor at 0, ring lying → zero accepted samples → dwell starved → 5 s
watchdog raised `TIMEOUT (dome stuck?)` for a move that had physically
completed. **Fix (MotionController):** "quiet arrival" — resting inside the
arc at zero drive with the sample stream stalled >1.5 s (longer than the
parked heartbeat) completes as a normal arrival (settle armed, busy()
released). Out-of-arc stalls still fault. BEHAVIOR.md D18; test:
`motion_stalled_tracking_inside_arc_arrives_quietly`.

**3. Streak-3 was beaten once at full drive.** One `[MAN] 23% (PWM)` +
`SEQUENCE CANCELLED` with the transmitter off, during a wire=−100 move:
motor noise produced 3 cadenced plausible pulses. **Fix (PwmIO):** streak
raised to 8 AND consecutive widths must agree within 150 µs (real RC frames
repeat near-identical widths; noise widths are random — ~1e-6 to fake). A
real stick still engages ≤160 ms after grab. BEHAVIOR.md D17.

**4. NOT a firmware bug — the transmitter-ON half.** With the controller
powered and untouched, `[MAN]` engaged repeatedly at sustained ±15…46% for
seconds at a time (sign-flipping, width-stable, starting from a motionless
dome — genuine frames, not noise) and drove the dome full circles, cancelling
sequences (manual outranks automation by design, D11). Something in the
powered controller chain emits dome-drive PWM when idle — most likely the
drive system's own auto-dome/dome channel output. Operator options: disable
the dome output/auto-dome on that controller, or `#DPPWMIN0` (+restart) if
this line should never command the dome, or recalibrate
`#DPPWMNEUTRAL/#DPPWMDEADBAND` if it turns out to be a trim offset (the
sign-flipping pattern argues against). The `[MAN]` log line now names the
culprit and magnitude either way.

86 host tests green; both profiles compile (display 954567 B / compact
947115 B). RaD reflash only — sensor ring untouched.

## 2026-08-20 (afternoon log 2:32pm) — transmitter-ON session: the single-pulse hole

Log `logs/rad_log_8_20_26_2-32pm.txt` (transmitter ON, user driving by remote,
then sequences). Three reported issues, one firmware root cause found and fixed:

**1. Phantom sequence cancel the user didn't perform.** `[MAN] -14% (PWM)` +
`SEQUENCE CANCELLED (manual override)` fired mid-sequence during a `wire=-100`
full-power move; `man` was already 0 on the next 250 ms debug sample (a <20 ms
blip — every genuine grab in the log shows SUSTAINED man values: 24/32/41%).
Root cause: with the transmitter ON, the receiver's genuine 50 Hz neutral
stream keeps the D17 streak permanently established, and the filter then
believed EVERY single pulse instantly. One motor-noise-shifted edge (≤150 µs,
inside the width-step tolerance — -14% ≈ -70 µs) reads as stick for one
staleness window and rung 2 cancels. The streak defense only ever covered the
transmitter-OFF case.

**2. The pre-monitor drive "stutter" — same hole, other direction.** A noise
pulse landing >150 µs off the train reset the streak to 1, so manual read 0
for ~8 frames + staleness ≈ 250 ms: motor cut mid-hold, then re-engaged —
rhythmic "hit a point and pause". Not reproducible with the serial monitor
because the Mac's USB ground quiets the PWM line (also why the earlier
noise-class faults only show on bench). Position-correlation is expected:
brush noise peaks at mechanical load spots.

**Fix (both): PulseTrain.h — pure, host-tested filter; PwmIO ISR reduced to
raw capture into an SPSC ring drained from loop().** Believed width is the
MEDIAN of the last 5 accepted widths (no single/double lying pulse can
surface); an isolated off-train width is absorbed (train kept — no dropout);
two consecutive agreeing off-train widths = genuine slam, train continues at
the new width (no re-arm gap, believed within ~100 ms); strikes closer than 4
pulses apart = coherent interference → restart (alternating-width noise can't
ride the absorption). D17 updated. 9 new regressions (95 total green):
`pulse_single_shifted_width_cannot_fake_manual`,
`pulse_single_far_outlier_does_not_drop_established_train`, slam/sweep/chaos/
stale/cadence cases. Both profiles compile (display 955167 B / compact
947751 B). RaD reflash only.

**3. USB unplug killed the RaD (needed droid reboot) — NOT a firmware logic
bug on current evidence.** The log ends at disconnect so it can't show the
event, but the pinned core (3.3.4) HWCDC was audited: after unplug
`usb_serial_jtag_is_connected()` goes false (SOF-based) and writes fall into a
non-blocking drop path — the loop cannot be starved indefinitely by console
output. Most likely the unplug transient (losing the Mac's ground/5 V
mid-session) brownout-crashed or hung the S3; an S3 that resets with USB-JTAG
persistence flags set can land in download mode and sit dead until a full
power cycle — matching "had to reboot the droid". Next time it happens, note
the LCD: screen still updating = RaD alive (look at the Syren path instead);
screen frozen/blank = board hung/off (power event). Bench practice: power the
RaD from the droid, and detach USB either before powering up or after powering
down; a USB isolator would remove the class entirely.

**Session otherwise clean:** no faults, sensor OK throughout, clean long parks
(rej flat at 262°), and the ~195–210° trap-arc lie at rest correctly held out
by the parked-hold (session ends parked at 205° with rej ticking 1/s — by
design; the 2026-08-20 late-evening move-start fix owns the next move's
anchor).

---

## 2026-12-12: unpushed commit pushed

`62706c8` (the 2026-08-20 single-pulse PWM fix) pushed to GitHub (Droid Bench job
`01-backup-unpushed-work`). `main` and `origin/main` now match. Next: Droid Bench job
`07-roam-wcbclient-bench` (WCBClient bump and the overdue bench check).

---

## 2026-12-30: WCB_Client 1.13.0 -> 1.20.0, the dome follows a channel move (2.1.0)

Vendored the 1.20.0 copy Uppity runs since 4.0.0-beta.4 (Uppity `4762a2c`, upstream `499fe6a`)
with its one patch (no flash writes from `update()`); `libs/WCB_Client/VENDORED.md`. `WcbLink`:
`setAutoJoin(false)` before `begin()`, channel-sync rank 255 (follows, never leads), transmit
watchdog on. No SoftAP on the RaD, so `onChannelMove` returns false and the library switches the
radio live; the main loop saves the channel as `#DPWCBCH` once the dome is still. A stranded dome
searches after 2 min hearing nobody, motors idle (`src/MeshStray.h`, 6 new host tests). BEHAVIOR D19,
COMMANDS (`#DPWCBCH`, `MeshChannel=` in `#DPSTATS`). Firmware 2.1.0.

101 host tests; display 981,323 B, compact 973,851 B. Compiled only. Bench card
`docs/BENCH-WCB-CLIENT-1-20.md`, Droid Bench jobs `2026-12-30-roam-wcb-1-20-bench` (replaces
`07-roam-wcbclient-bench`; also re-checks the Aug 20 fixes) then three short channel-move jobs.

Note: 1.20.0 still restores learned peers that 1.13.0 (auto-join on by default) may have saved in
NVS namespace `wcb_peers`; with qty 3 and three WCBs there should be none.

---

## 2026-12-30 (evening): 2.1.0 on the droid, Part 1 bench PASS

Droid Bench job `2026-12-30-roam-wcb-1-20-bench`, all 10 steps passed (details in
`docs/BENCH-WCB-CLIENT-1-20.md` Results). Settings survived the flash; Sabé moves the dome over
the mesh; three full-speed sequences (TX off, after a 1 min park, TX on untouched) all clean with
no `[MAN]`, no cancel/timeout, every leg the short way, so the 2026-08-20 phantom-manual and
move-start anchor fixes are confirmed on the droid. Stick drive smooth. Sabé's E-STOP stopped
the dome over the mesh and `:DPH` released and homed. Counters clean (`InvalidLines=0`,
`SensorJumps=0`, `MeshDropped=0`). Next: the three channel-move jobs (Parts 2-4). 2.1.0 is still
uncommitted.

---

## 2026-12-30 (evening): Part 2 PASS, periscope moved the mesh to channel 6

Droid Bench job `2026-12-30-roam-channel-move-out`: `#PMESHMOVE6` -> `MESH on channel 6 with the
mesh; nothing was restarted`, saved. Details in `docs/BENCH-WCB-CLIENT-1-20.md` Results. Todd's
rule: the dome must not turn while the periscope USB is plugged in; added an unplug step to
`2026-12-30-roam-channel-move-back` before the Sabé dome move. The droid is split right now
(periscope + dome on 6, WCBs + Sabé on 1). Next: `2026-12-30-roam-channel-check` (Part 3), then
move-back (Part 4).

---

## 2026-12-30 (evening): Parts 3-4 PASS, 2.1.0 bench complete

`2026-12-30-roam-channel-check`: the dome followed the periscope to channel 6, saved
`#DPWCBCH=6`, and booted back onto 6 after `#DPRESTART`. `2026-12-30-roam-channel-move-back`:
`#PMESHMOVE1`, the dome followed back at once, Sabé and WCB1/WCB2 rejoined within ~25 s (WCB3 off
for the session), Sabé moved the dome with the periscope USB unplugged. Details in
`docs/BENCH-WCB-CLIENT-1-20.md` Results. Boot showed `restored 1 learned peer(s)` (WCB5, the
periscope, left over from 1.13.0's auto-join, as the note above predicted): harmless, left alone.
Whole droid on channel 1. Next: commit 2.1.0 and push (Droid Bench `2026-12-30-roam-commit-2-1-0`).

---

## 2026-12-30 (evening): 2.1.0 released

2.1.0 committed and pushed (`93e9780`, Droid Bench `2026-12-30-roam-commit-2-1-0` done). README
brought up to date for it (channel following, manual-input filter, settings carry over from 2.0.0,
`#DPWCBQTY` now matters because auto-join is off). Tagged `v2.1.0` and published as the latest
GitHub release with full flash images for both boards, built from a clean export of `93e9780`
(101 host tests; display 981,323 B, compact 973,851 B). Only the display board was benched.
