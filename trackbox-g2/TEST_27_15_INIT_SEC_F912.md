# TrackBox Gen2 — 27.15 INIT + SEC + F912, test only

Reference: immutable commit 88844477b937a4513b0b2bc7814326a0d632b099 (27.14); branch trackbox-g2-27-14-reference.
Test observations: F912 ATT TX result 0000 at 15 s, no application reply, timeout at 19 s; ITS closure ATT OK, GAP 0x0205 (517). Operator confirmed SE5000 visible in nRF Connect afterwards. No evidence that recording failed or that the missing reply was caused specifically by authentication.

Changes:
- Explicit secure-link verification: encrypted, authenticated, bonded, 16-byte key; LE Secure Connections + MITM. Numeric comparison requires fresh physical CONF after comparing both displays. BACK rejects by ending the session. No bond deletion, no blind confirmation or library connection retry. One bounded security attempt (30 s).
- Separate one-time StartCommunication before F912, with exact positive response C1 EA 8F. This is a hypothesis for the experimental diagnostic application, not a documented requirement of the ITS Bluetooth transport. No fallback, no repeat after failure.
- F912 only after successful initialization, with the next request 900 s after valid reply. No other diagnostic identifier, speed, clock or Wi-Fi; no extra manual read. Existing controlled close and recorder.
- GAP authentication-related failures lock retry; keep original fault record and GAP code. Local ATT confirmation is not proof the peer processed an application message.
- SECR code 0001 / aux 1007 means successful procedure plus observed encryption/authentication/bond and 16-byte key; aux in archived older records may not have this interpretation.

Local tests: original recorder, asynchronous GATT guard, F912 scheduler and new C++ startup/security/scheduling checks; source checks. Physical BLE/tachograph behavior remains untested. Existing unauthenticated bond can be rejected intentionally; do not delete bonds or weaken verification to bypass it.

Safety: for simulator or authorized workshop bench only, not for normal driving or an in-service tachograph. Stop if any fault or failure; do not reset, power-cycle, modify recording, or repeatedly try connecting to a tachograph. Leave the tachograph recording functions untouched and obtain authorized workshop confirmation before any real-world operation.

References:
- EU smart tachograph ITS transport protocol v1.0: https://transport.ec.europa.eu/document/download/3a4d7117-81d7-4238-b2f2-d74a0cc838aa_en
- EU 2018/502 Annex (Appendix 8 table, Start Communication): https://eur-lex.europa.eu/eli/reg_impl/2018/502/oj/eng
- NimBLE-Arduino 2.5.1: https://github.com/h2zero/NimBLE-Arduino/tree/2.5.1
