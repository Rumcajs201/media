#include "../TrackBox_Gen2/TrackBoxOdoOnly.h"
#include <cassert>
#include <cstdio>
using namespace tbodo;
int main() {
  for(unsigned mask=0; mask<8; ++mask)
    for(unsigned key=0;key<=32;++key)
      assert(securityOk(mask&1,mask&2,mask&4,key)==(mask==7 && key==16));
  assert(allowedStartRequest(START_REQUEST,sizeof(START_REQUEST)));
  assert(!allowedRequest(START_REQUEST,sizeof(START_REQUEST)));
  assert(!allowedStartRequest(REQUEST,sizeof(REQUEST)));
  for(size_t i=0;i<sizeof(START_REQUEST);++i){
    uint8_t changed[sizeof(START_REQUEST)];
    for(size_t j=0;j<sizeof(changed);++j)changed[j]=START_REQUEST[j];
    changed[i]^=1;
    assert(!allowedStartRequest(changed,sizeof(changed)));
  }
  const uint8_t c1[]={0x80,0xF0,0xEE,0x03,0xC1,0xEA,0x8F,0x9B};
  const uint8_t negative[]={0x7F,0x81,0x22};
  const uint8_t bad[]={0xC1,0x8F,0xEA};
  assert(parseStart(c1,sizeof(c1)));
  assert(parseStart(c1+4,3));
  assert(!parseStart(c1,sizeof(c1)-1));
  assert(!parseStart(negative,sizeof(negative)));
  assert(!parseStart(bad,sizeof(bad)));
  assert(!parseStart(REQUEST,sizeof(REQUEST)));
  for(size_t i=0;i<sizeof(c1);++i){
    uint8_t changed[sizeof(c1)];
    for(size_t j=0;j<sizeof(c1);++j)changed[j]=c1[j];
    changed[i]^=1;
    assert(!parseStart(changed,sizeof(changed)));
  }
  Startup init;
  Schedule odo;
  const uint32_t start=UINT32_MAX-100;
  assert(!init.begin());
  init.reset();odo.reset();
  assert(!init.ready(start));
  assert(!init.accept(start));
  assert(init.begin());
  assert(!init.begin());
  assert(init.waiting());
  assert(!init.ready(start));
  assert(init.accept(start));
  assert(!init.accept(start));
  assert(!init.begin());
  assert(!init.ready(start+START_SETTLE_MS-1));
  assert(init.ready(start+START_SETTLE_MS));
  unsigned reads=0;
  uint32_t t=start+START_SETTLE_MS;
  // 96 reads over 24 h; no intervening startup or additional read.
  for(unsigned i=0;i<96;++i) {
    assert(init.ready(t));
    assert(!init.mayStart());
    assert(odo.begin(t));++reads;
    assert(!odo.begin(t));
    assert(odo.accept(t+50));
    assert(!odo.begin(t+50+INTERVAL_MS-1));
    assert(odo.secondsLeft(t+50)==900);
    t+=50+INTERVAL_MS;
  }
  assert(reads==96);
  init.stop();odo.stop();
  assert(!init.ready(t));assert(!init.begin());assert(!odo.begin(t));
  // Failed C1 / no response: stop before first F912.
  init.reset();odo.reset();assert(init.begin());
  assert(!init.ready(t+START_TIMEOUT_MS));init.stop();odo.stop();
  assert(!init.accept(t+START_TIMEOUT_MS+1));assert(!init.begin());
  assert(!odo.begin(t+INTERVAL_MS));
  // F912 timeout after successful init: late response does not rearm.
  init.reset();odo.reset();assert(init.begin());assert(init.accept(t));
  assert(init.ready(t+START_SETTLE_MS));assert(odo.begin(t+START_SETTLE_MS));
  init.stop();odo.stop();
  assert(!odo.accept(t+START_SETTLE_MS+RESPONSE_TIMEOUT_MS+1));
  assert(!odo.due(t+INTERVAL_MS));
  std::puts("PASS 27.15: startup frame, single-init gate, strict security flags, 24h scheduling with millis wrap, fail-closed");
}
