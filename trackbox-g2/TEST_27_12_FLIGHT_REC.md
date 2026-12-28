# 27.12 — REC (diagnostic only, on standstill)
Full version: 2026.12.28.27.12-FLIGHT-REC-TEST. Based on 27.11; pins, pairing parameters, existing dashboard and diagnostics DIDs unchanged. Do not treat as a proven cure.

## Operation
- Normal boot: screen REC 27.12, BOOT count and reset reason. No automatic scan/connect.
- First clean boot: BACK once starts a single manual session. Never do this while driving.
- After an interrupted session: wait at least 60 s from boot; independently check whether SE5000 Bluetooth is available. First BACK arms, second BACK within 15 s gives one manual start. If not visible, do not attempt to connect. Guard stays set in NVS until a locally observed orderly close.
- During active connection BACK initiates orderly ITS/GAP close, as in 27.11. Unexpected loss or unknown close blocks retries in that boot. A connect attempt with unknown link result is also blocked. CONFIRM when idle/error is log-only, never erases pairing. PUSH + RESET recovery unchanged.
- On BLE STOP, stop trials. CONFIRM shows log pages. Photograph first two pages (REC 27.12 LOG, REC OSTATNI BLAD); further presses show recent events. Serial Monitor 115200 dumps all 144 events. Do not force repeated resets/vehicle tachograph power cuts.

## Recorder
Namespace tb27diag uses the existing NVS partition, no new partition. Persistent dirty marker written before scan/connect, boot counter and ESP reset reason. Ring: last 144 metadata events with ms uptime, DID, credit balance, FIFO depth, flags, optional result, no driver/passkey/position/speed payloads. RTC no-init memory is integrity-checked; not guaranteed to survive any specific reset. Flash snapshot at test start, once per 60s when established diagnostics idle, and after detected fault. Hard power loss can lose uncheckpointed events. Dirty marker remains durable. NVS failure blocks future connection attempts. Trace CRC-like FNV checksum rejects corrupt/partial data. Last fault protected from an idle reboot or an older periodic snapshot.

## Evidence
Host tests execute real header/runtime with mock BLE globals, NVS and clock: 10 cases pass (ring wrap/integrity, manual recovery gate, dirty marker, warm reset, power loss, idle reboot, latest fault, clean close, failed storage, DID extraction). No real tachograph or real flash/power-loss test. Compile and publication require CI. Local ATT/GAP is not a tachograph-side release acknowledgement. User must test only at standstill; tachograph is a regulated safety-critical device.
