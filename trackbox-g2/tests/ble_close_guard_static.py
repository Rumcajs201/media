#!/usr/bin/env python3
"""Static guard checks only. These do NOT simulate BLE or the SE5000."""
from pathlib import Path
import re

src = Path("trackbox-g2/TrackBox_Gen2/TrackBox_Gen2.ino").read_text(encoding="utf-8")

assert '2026.12.11.27.10-BLE-CLOSE-TEST' in src
assert 'BLE SAFE 27.10' in src
assert 'BLE_RECONNECT_COOLDOWN_MS = 60000UL' in src
assert 'BLE_CLOSE_CONFIRM_TIMEOUT_MS = 10000UL' in src
assert 'bleGapDisconnectSeen = true;' in src
assert 'beginControlledBleClose("F902 TIMEOUT")' in src
assert 'bleCloseUnconfirmed = true;' in src
assert 'if (bleClosePending || bleCloseUnconfirmed)' in src
assert 'if (bleWasConnected && !bleGapDisconnectSeen)' in src
assert 'bleLastGapDisconnectMs = millis();' in src

# The timeout path must initiate the guarded shutdown, not a raw disconnect.
grace = src.split('// Finish F902 receive-only grace', 1)[1].split('// Restore normal dashboard', 1)[0]
assert 'beginControlledBleClose("F902 TIMEOUT")' in grace
assert 'client->disconnect()' not in grace
assert 'NimBLEDevice::deleteClient' not in grace

# Only BACK enters restartConnection; no auto-restart after F902.
body = src.split('void restartConnection()', 1)[1].split('// SETUP', 1)[0]
assert 'bleClosePending || bleCloseUnconfirmed' in body
assert 'BLE_RECONNECT_COOLDOWN_MS' in body
assert 'if (client->isConnected())' in body
assert 'beginControlledBleClose("MANUAL BACK")' in body

# One disconnect call in the centralized close routine.
close_fn = src.split('void beginControlledBleClose(', 1)[1].split('void showF902Trace()', 1)[0]
assert close_fn.count('client->disconnect()') == 1
assert close_fn.index('closeItsSession()') < close_fn.index('client->disconnect()')

print("PASS: 27.10 controlled BLE close source invariants (static only)")
