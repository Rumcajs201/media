from pathlib import Path
s = (Path(__file__).resolve().parent.parent / "TrackBox_Gen2/TrackBox_Gen2.ino").read_text()
assert s.count("sendDiagPacket(")==2
assert s.count("sendOdometerRequest(")==2
assert s.count("submitGatt(tbgatt::FIFO,")==1
assert "tbodo::allowedRequest(data,length)" in s
assert "odoSchedule.begin(millis())" in s
assert "odoSchedule.accept(millis())" in s
assert "odoSchedule.stop();" in s
assert s.count("startEverything();")==1
assert "if(diagPermitBack())startEverything();" in s
assert s.count("client->disconnect()")==1
for forbidden in ("sendSpeedRequest(", "sendTimeRequest(", "sendDailyDriveRequest(",
                  "sendRestProbeRequest(", "sendStartCommunication(", "WiFi.begin(",
                  "deleteAllBonds(", "writeValue("):
    assert forbidden not in s, forbidden
loop=s[s.index("void loop()"):]
assert "odoSchedule.due(now)" in loop and "tbodo::RESPONSE_TIMEOUT_MS" in loop
assert "processCredits();" in loop and "processCreditReturn();" in loop
assert "sendOdometerRequest()" in loop
print("PASS source: only F912 FIFO TX; manual connect; no Wi-Fi, StartComm or other DID TX")
