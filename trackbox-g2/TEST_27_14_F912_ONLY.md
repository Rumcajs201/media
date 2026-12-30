# TrackBox G2 27.14 — isolated F912 interval test (2026-12-30)
Reference: 27.13 on branch trackbox-g2-27-13-reference, commit 99329e9290a6e874731ca2952fd13f0862d5f0b1.
- One manually started BLE connection, one F912 after ITS readiness, then one every 900 seconds following a valid response.
- No F902, F90B, F99A, F997, StartCommunication, manual extra reads or Wi-Fi in test mode. FIFO allowlist accepts only the exact F912 frame.
- Maintain original ITS credit transport, asynchronous GATT guard, conservative closure, persistent recorder and recovery partition. No pin changes.
- Display last odometer reading (km), F912 state and time until next read. Successful responses schedule next read. Missing credit when due (>10 s), negative/malformed response or ATT failure stops polling. Application timeout 3.5 s from ATT success. No automatic reconnect or retry. BACK remains manual; CONF reads diagnostic record when stopped.
- C++ scheduler, parser, allowlist, simulated 24h, rollover, prior GATT and recorder tests plus source checks. CI firmware compile required.
- Physical BLE stability unverified. Test on simulator or stationary workshop setup only; stop testing if tachograph functionality is affected, do not reset tachograph power. Obtain workshop assistance if malfunction persists.
