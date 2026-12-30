# Bench card: WCB_Client 1.20.0, the Aug 20 fixes, and following a channel move

Firmware 2.1.0 (RaD only, sensor ring untouched). Droid Bench jobs, in order:
`2026-12-30-roam-wcb-1-20-bench` (dome USB), `2026-12-30-roam-channel-move-out` (periscope USB),
`2026-12-30-roam-channel-check` (dome USB), `2026-12-30-roam-channel-move-back` (periscope USB).
The app's monitor watches one board per job, which is why the channel move is split.

## What changed

- Vendored WCB_Client 1.13.0 -> 1.20.0, the copy Uppity runs since 4.0.0-beta.4, with its one patch
  (no flash writes from `update()`). See `RadFirmware/libs/WCB_Client/VENDORED.md`.
- `setAutoJoin(false)` before `begin()`: peers are WCBs 1..`#DPWCBQTY` plus Sabé (20), nothing learned.
- Channel sync, BEHAVIOR.md D19: rank 255 (follows, never leads). The dome has no access point, so the
  library switches the radio live: no restart, position and polarity kept. The new channel is saved as
  `#DPWCBCH` once the dome is still (no move, no stick, no sequence).
- `MeshStrayWatch` (src/MeshStray.h, host-tested): a dome that hears nobody for 2 min, with nothing
  moving, looks on the other channels once (about 2 s deaf), then after 5, 15, 30 min.
- Transmit watchdog on: if the WCBs stop answering, ESP-NOW is restarted and a `[WCB]` line says so.
- `#DPSTATS` shows `MeshChannel=`.
- Build: 101 host tests; display 981,323 B (29 %), compact 973,851 B (74 %). Compiled only: not yet on the droid.

## Checks

**Part 1, dome USB (job `2026-12-30-roam-wcb-1-20-bench`)**

1. Drive controller's idle dome output quieted (auto-dome/dome channel off, or `#DPPWMIN0` + restart).
2. Flash; `#DPSTATUS` shows `2.1.0`, sensor OK; `#DPCONFIG` shows settings kept (`#DPWCBCH=1`, password SET).
3. `#DPDEBUG1`: `wcb=sabe`. A Sabé dome button moves the dome (`MeshRx` rises in `#DPSTATS`).
4. Aug 20, transmitter OFF: full-speed sequence `:DPA90,100:W2:A-90,100:W2:A170,100:W2:H`. No `[MAN]`,
   no `SEQUENCE CANCELLED`, no `TIMEOUT`, no wrong-way drive. Park one minute, run it again (move-start anchor).
5. Aug 20, transmitter ON, untouched: same sequence, still no `[MAN]`. Then drive by stick: `[MAN]` engages, smooth, no stutter.
6. Sabé's E-STOP over the mesh during `:DPR25`: `estop=1`, `wire=0`, the dome stops. `:DPH` releases and homes.

**Part 2, periscope USB (`2026-12-30-roam-channel-move-out`)**: `#PMESHMOVE6` -> `MESH on channel 6 with the mesh`.

**Part 3, dome USB (`2026-12-30-roam-channel-check`)**: `#DPSTATS` `MeshChannel=6`; `#DPCONFIG` `#DPWCBCH=6`
(followed and saved); `#DPRESTART`; `MeshChannel=6` again (boots where it was moved).

**Part 4, periscope USB (`2026-12-30-roam-channel-move-back`)**: `#PMESHMOVE1` -> `MESH on channel 1 with the mesh`;
`#PSTATUS` shows all WCBs and Sabé; a Sabé dome button moves the dome (the dome came back too).

## Not tested by this card

- A move started by the WCBs themselves (needs WCB 7.1+). Before any WCB goes to 7.1+, the plan in
  Uppity's docs/BENCH-WCB-CLIENT-1-20.md still applies: Sabé pins WCB_Client 1.9.10 and cannot follow.
- The stray search (needs the dome left alone on a wrong channel for 2+ minutes).
- The transmit watchdog's recovery.

## Results

**Part 1, 2026-12-30: PASS, all 10 steps.** Log `Droid Bench/logs/2026-12-30_162701_2026-12-30-roam-wcb-1-20-bench.txt`.

- Flashed 2.1.0 (981,323 B). Sensor OK at 226 (home 240); `#DPWCBCH=1`, password SET, `MeshChannel=1`: settings survived.
- Sabé dome button: `wcb=sabe`, mesh move to 200 and stop; `MeshRx` 2 -> 30 over the session, `MeshDropped=0`.
- Three full-speed sequences (TX off, TX off after a 1 min park, TX on untouched): every leg reached its
  target (330 / 150 / 50 / home 240, within 2 deg), each the short way (330->150 is the 180 deg tie),
  no `[MAN]`, no CANCELLED/ABORTED/TIMEOUT, `fault=NONE`, `jmp=0`. The Aug 20 phantom-manual and
  parked-anchor fixes hold on the droid.
- Stick: `[MAN]` engaged only when Todd drove it, 10-41 % both ways, full turns past 0 deg, no stutter reported.
- E-STOP during `:DPR25`: `estop=1`, wire 0 within one readout, dome held (174 -> 178 coast); `:DPH`
  released it and homed to 240; `MeshEstops=1`.
- Counters at the end: `InvalidLines=0`, `SyrenChecksumErrors=0`, `SensorJumps=0`, `SensorStaleEvents=0`,
  `SensorRejectedRate=109` (all during motion, flat at rest: the rate guard working, not a fault).

**Part 2, 2026-12-30: PASS.** Log `Droid Bench/logs/2026-12-30_164523_2026-12-30-roam-channel-move-out.txt`.

- `#PMESHMOVE6` from the periscope: operator move announced (1.5 s), then
  `MESH on channel 6 with the mesh; nothing was restarted` and `PERSIST=saved settings`. No refusal.
- Whether the dome followed is Part 3's job (checked on the dome itself).
- Rule from Todd: the dome must not turn while the periscope USB is plugged in (it would rip the
  cable). Part 4 now unplugs the periscope before Sabé turns the dome.

**Part 3, 2026-12-30: PASS.** Log `Droid Bench/logs/2026-12-30_164622_2026-12-30-roam-channel-check.txt`.

- `#DPSTATS` `MeshChannel=6` and `[WCB] #DPWCBCH=6 saved (followed the mesh)`: the dome followed and saved.
- After `#DPRESTART` the dome booted straight onto channel 6 (`joined mesh as device 4 ... ch 6`, `MeshChannel=6`).
- Seen at boot: `auto-joined WCB5` / `restored 1 learned peer(s)`. This is the leftover predicted in the
  card notes: 1.13.0 (auto-join on) learned the periscope (id 5) into NVS `wcb_peers`, and 1.20.0
  restores saved peers even with auto-join off. Harmless (the periscope is a real member, and only
  ever adds a peer), so left alone. `clearLearnedPeers()` would remove it if ever wanted.

**Part 4, 2026-12-30: PASS.** Log `Droid Bench/logs/2026-12-30_164715_2026-12-30-roam-channel-move-back.txt`.

- `#PMESHMOVE1` from the periscope: `MESH on channel 1 with the mesh; nothing was restarted`, saved.
- `#PSTATUS` over the next ~25 s: Roam-A-Dome (4) online right away (it followed back), then Sabé (20),
  Body (1) and Plate (2). WCB3 offline: Todd notes the dome WCB was powered off, expected.
- Periscope USB unplugged first (Todd's rule), then a Sabé dome button moved the dome: whole droid
  back together on channel 1.

**All four parts PASS.** Still not tested: WCB-led moves (7.1+), the stray search, the transmit watchdog.
