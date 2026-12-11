# TrackBox Gen2 27.10 BLE close guard — prototype diagnostic, not field-validated

Base: exact 27.05 source SHA `12e42dc53ae082d301b4574ff65786b2d7a3a764`.
Test branch: `test/trackbox-27-10-ble-close-guard`.
Version identity: `2026.12.11.27.10-BLE-CLOSE-TEST`.
Hardware: ESP32-S3 N16R8, SH1106 128x64, original pins unchanged.
Dependencies in CI: Arduino ESP32 core 3.3.7, NimBLE-Arduino 2.5.1, U8g2.

## Actual changes from 27.05

- A centralized `beginControlledBleClose()` handles intentional ITS close followed by a BLE disconnect command. It stops diagnostic sends first.
- The firmware does NOT interpret `disconnect() == true` as proof that disconnect completed. Only NimBLE `onDisconnect()` counts as confirmed locally.
- Wait up to 10 s for `onDisconnect()`. When absent, keep the client in memory, block further BLE attempts on BACK, and report `BLE STOP / Brak onDisconnect / Retry ZABLOKOWANY`.
- On confirmed disconnection, display `BLE CLOSED / onDisconnect OK`; allow another MANUAL BACK only after a 60-s cooldown. No automatic retry is added.
- BACK while still connected only starts controlled closure, not an immediate reconnect. A separate BACK after confirmed closure and cooldown starts a new connection.
- Client deletion is deferred until after confirmed disconnection; startup failure before successful BLE link can still clean up the incomplete client object.
- No changes to F902/F912/F90B/F99A/F997 protocol requests, pinout, UI dashboard, or BLE pairing settings.
- Original 27.05 production baseline remains untouched, including its binary and source in `baseline/trackbox-g2-27-05-working-not-stable`.

## Test expectations — standstill only

1. Verify splash screen `BLE SAFE 27.10`, not `START UI 27.05`.
2. Confirm readouts on the dashboard. No claims of stability until field test.
3. If `F902 TIMEOUT` happens: check for subsequent `BLE CLOSED / onDisconnect OK` (confirmed at local ESP32 stack, not independently by SE5000).
4. If the OLED displays `BLE STOP`, do NOT force repeated restarts; log serial and stop test.
5. After a clean `BLE CLOSED`, wait at least 60 s before deliberately pressing BACK again.
6. If the tachograph's Bluetooth still appears stuck after a confirmed local BLE event, that disproves any assumption that local confirmation necessarily implies remote cleanup. Stop trials and escalate to vehicle workshop/vendor with evidence.

**Safety limits:**
- An unplanned ESP32 power reset can bypass software RAM guards. It is NOT safe to treat that as proof of a clean ITS/BLE termination.
- `onDisconnect()` only proves that the local BLE stack observed a disconnection event, not that the tachograph's ITS application state is clean.
- Boot-time connection remains as in 27.05; do not power-cycle the TrackBox repeatedly to force pairing.
- Driver tachograph is safety-critical; do not run new tests while driving. Avoid deliberate tachograph power cuts, pairing resets, or repeated retries.
- This experiment is not a proven cure for SE5000 Bluetooth lockups and should not be called stable before long-duration tests.

## Test evidence

The static source checks are located in `trackbox-g2/tests/ble_close_guard_static.py`. GitHub Actions builds for ESP32-S3 with the original dependencies. Static checks and compiler pass do not simulate the vehicle tachograph.
