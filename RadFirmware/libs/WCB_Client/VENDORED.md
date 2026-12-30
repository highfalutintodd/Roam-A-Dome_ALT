# WCB_Client, vendored

Greg Hulette's WCB_Client (MIT, https://github.com/greghulette/WCBClient), version 1.20.0, upstream
commit `499fe6a` (2026-10-23). Taken 2026-12-30 from the Uppity Spinner repo (branch `v4`, commit
`4762a2c`, `UppityFirmware/libs/WCB_Client`), the copy Uppity has run since 4.0.0-beta.4. Before
this it was the 1.13.0 tag.

**One local patch**, marked `UPPITY PATCH`, in `src/WCB_Client.cpp`: `_csSaveNeverMiss()` returns at
once. Upstream it writes a small set to flash from `update()` whenever a temporary device first shows
up, motor running or not. Re-apply it on every update, and look for new `Preferences` writes
(`grep -n "Preferences" src/WCB_Client.cpp`): the learned-peer ones are reached only with auto-join
on, which `src/WcbLink.cpp` turns off before `begin()`. Uppity's later second patch (`heardLately`,
for its board list) is not needed here and is left out.

Only `src/`, `library.properties`, `LICENSE`, `README.md` and `keywords.txt` were replaced. The
`examples/`, `docs/` and `CLAUDE.md` here are still the 1.13.0 ones (upstream reference only, never
compiled). Both profiles in `../../sketch.yaml` build against this folder (`- dir: libs/WCB_Client`).

To update: copy the same files from a newer commit, re-apply the patch, note it here, run the three
build checks in `CLAUDE.md`, and re-run the mesh part of the bench card (docs/BENCH-WCB-CLIENT-1-20.md).
