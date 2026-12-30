from pathlib import Path
s = (Path(__file__).resolve().parent.parent / "TrackBox_Gen2/TrackBox_Gen2.ino").read_text()
assert s.count("sendDiagPacket(")==3
assert s.count("sendOdometerRequest(")==2
assert s.count("sendInitialCommunication(")==2
assert s.count("submitGatt(tbgatt::FIFO,")==1
assert "tbodo::allowedStartRequest(data,length)" in s
assert "tbodo::allowedRequest(data,length)" in s
assert "startup.ready(millis()) &&" in s
assert "startup.accept(millis())" in s
assert "startup.stop();" in s and "odoSchedule.stop();" in s
assert s.count("startEverything();")==1
assert "if(diagPermitBack())startEverything();" in s
assert s.count("client->disconnect()")==1
assert "setSecurityAuth(true,true,true)" in s
assert "setConnectRetries(0)" in s
assert "if(!linkSecurityOk())" in s
assert "NimBLEDevice::startSecurity(handle,&rc)" in s
assert s.count("injectConfirmPasskey(")==1
assert "if(asking && pressed(PIN_CONFIRM" in s
assert "if(challengeSeen)return false" in s
assert "if(sessionSecurityFault)" in s
for forbidden in ("sendSpeedRequest(", "sendTimeRequest(", "sendDailyDriveRequest(",
                  "sendRestProbeRequest(", "sendStartCommunication(", "WiFi.begin(",
                  "deleteAllBonds(", "writeValue(", "client->secureConnection("):
    assert forbidden not in s, forbidden
loop=s[s.index("void loop()"):]
assert "odoSchedule.due(now)" in loop and "tbodo::RESPONSE_TIMEOUT_MS" in loop
assert "tbodo::START_TIMEOUT_MS" in loop and "startup.mayStart()" in loop
assert "startup.ready(now) && odoSchedule.due(now)" in loop
assert "processCredits();" in loop and "processCreditReturn();" in loop
print("PASS 27.15 source: one startup, secured scheduled F912 only, manual connection, no Wi-Fi and no diagnostic retry")
