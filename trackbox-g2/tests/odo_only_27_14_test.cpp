#include "../TrackBox_Gen2/TrackBoxOdoOnly.h"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace tbodo;

int main() {
  Schedule s;
  assert(!s.due(0) && !s.begin(0)); // boot does not connect/poll
  s.reset();
  assert(s.due(0) && s.begin(0));
  assert(s.waiting() && !s.begin(1) && !s.due(999999));
  assert(s.accept(100));
  assert(!s.accept(101) && s.secondsLeft(100)==900);
  assert(s.secondsLeft(101)==900 && s.secondsLeft(1100)==899);
  assert(!s.due(900099) && s.secondsLeft(900099)==1);
  assert(s.due(900100) && s.secondsLeft(900100)==0);
  assert(s.begin(900100) && !s.begin(900100));
  assert(s.accept(900200) && s.secondsLeft(900200)==900);
  // 24-hour simulation: only four reads per hour, plus initial read.
  s.reset(); unsigned sent=0;
  for(uint32_t now=0;now<=86400000;now+=1000) {
    if(s.due(now)){assert(s.begin(now));++sent;assert(s.accept(now));}
  }
  assert(sent==97);
  // Clock rollover; no early send.
  s.reset(); constexpr uint32_t nearWrap=0xFFFFFF00U;
  assert(s.begin(nearWrap));assert(s.accept(nearWrap));
  assert(!s.due(uint32_t(nearWrap+INTERVAL_MS-1)));
  assert(s.due(uint32_t(nearWrap+INTERVAL_MS)));
  assert(s.begin(uint32_t(nearWrap+INTERVAL_MS)));
  // All failures permanently stop this session; no retry from timer or late RX.
  s.stop(); assert(!s.due(12345678) && !s.begin(12345678) && !s.accept(12345678));

  assert(checksum(REQUEST,7)==REQUEST[7] && allowedRequest(REQUEST,8));
  uint8_t other[8]; memcpy(other,REQUEST,8);
  other[6]=2; other[7]=checksum(other,7); assert(!allowedRequest(other,8));
  for(size_t i=0;i<8;++i){memcpy(other,REQUEST,8);other[i]^=1;assert(!allowedRequest(other,8));}
  assert(!allowedRequest(nullptr,8) && !allowedRequest(REQUEST,7));
  uint32_t raw=0;
  const uint8_t uds[]={0x62,0xF9,0x12,0x00,0x01,0x86,0xA0};
  assert(parse(uds,sizeof uds,raw)==Reply::Valid && raw==100000);
  uint8_t kwp[]={0x80,0xF0,0xEE,7,0x62,0xF9,0x12,0x00,0x01,0x86,0xA0,0};
  kwp[11]=checksum(kwp,11);
  assert(parse(kwp,sizeof kwp,raw)==Reply::Valid && raw==100000);
  kwp[11]^=1; assert(parse(kwp,sizeof kwp,raw)==Reply::Invalid);
  kwp[3]=6;kwp[11]=checksum(kwp,11);assert(parse(kwp,sizeof kwp,raw)==Reply::Invalid);
  const uint8_t invalid[]={0x62,0xF9,0x12,0xFB,0,0,0};
  assert(parse(invalid,sizeof invalid,raw)==Reply::Invalid && raw==100000);
  const uint8_t speed[]={0x62,0xF9,0x02,0,0};
  assert(parse(speed,sizeof speed,raw)==Reply::Unexpected);
  const uint8_t nrc[]={0x7F,0x22,0x22};
  assert(parse(nrc,sizeof nrc,raw)==Reply::Negative);
  uint8_t kwpNrc[]={0x80,0xF0,0xEE,3,0x7F,0x22,0x78,0};
  kwpNrc[7]=checksum(kwpNrc,7);
  assert(parse(kwpNrc,sizeof kwpNrc,raw)==Reply::Negative);
  assert(parse(uds,6,raw)==Reply::Invalid && parse(nullptr,0,raw)==Reply::Invalid);
  std::puts("PASS F912 ONLY: 15 min + rollover + no retry + allowlist + valid/invalid RX");
}
