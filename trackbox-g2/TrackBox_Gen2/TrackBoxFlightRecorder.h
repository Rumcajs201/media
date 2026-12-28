#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// Fixed POD only: no pointers, Strings, allocations or flash access.
namespace tbflight {
constexpr uint32_t MAGIC=0x54423212UL;
constexpr uint16_t CAP=144;
constexpr uint32_t CHECKPOINT_MS=60000UL;
enum EventKind : uint8_t {
  EV_BOOT=1, EV_MANUAL, EV_SCAN_BEGIN, EV_SCAN_RESULT, EV_CONNECT_BEGIN, EV_CONNECT_RESULT,
  EV_SECURE_BEGIN, EV_SECURE_RESULT, EV_ITS_SETUP, EV_TX_BEGIN, EV_TX_RESULT, EV_RX_FRAME,
  EV_CREDIT_RX, EV_CREDIT_TX, EV_CREDIT_RESULT, EV_CLOSE_BEGIN, EV_CLOSE_WRITE,
  EV_GAP_CMD, EV_GAP_EVENT, EV_FAULT, EV_TIMEOUT, EV_HEAP_SAMPLE
};
struct Event {
  uint32_t ms;
  int32_t credits;
  uint16_t code;
  uint16_t aux;
  uint8_t kind, state, fifo, flags;
};
static_assert(sizeof(Event)==16, "Flight event layout");
struct Trace {
  uint32_t magic, boot, uptimeMs, freeHeap, minHeap;
  int32_t gapReason, bootReason, endResetReason;
  uint16_t head, count, lastTx, lastRx;
  uint8_t started, source, closeResult, reserved;
  char reason[28];
  Event events[CAP];
  uint32_t check;
};
static_assert(sizeof(Trace)<2600, "Keep RTC/NVS snapshots small");
inline uint32_t checksum(const Trace& t) {
  // Hash object representation; initialized by memset, no external input.
  const auto* p=reinterpret_cast<const uint8_t*>(&t);
  uint32_t h=2166136261UL;
  for(size_t i=0;i<offsetof(Trace,check);++i) { h^=p[i]; h*=16777619UL; }
  return h;
}
inline void seal(Trace& t) { t.check=checksum(t); }
inline bool valid(const Trace& t) {
  return t.magic==MAGIC && t.boot!=0 && t.head<CAP && t.count<=CAP &&
    t.started<=1 && t.source<=2 && t.check==checksum(t);
}
inline void initialize(Trace& t, uint32_t boot, int32_t reason) {
  memset(&t,0,sizeof(t)); t.magic=MAGIC; t.boot=boot; t.bootReason=reason;
  t.gapReason=-1; t.endResetReason=-1; seal(t);
}
inline void add(Trace& t, const Event& e) {
  t.check=0; t.events[t.head]=e; t.head=(t.head+1)%CAP;
  if(t.count<CAP) ++t.count;
  t.uptimeMs=e.ms; seal(t);
}
inline const Event& at(const Trace& t,uint16_t i) {
  // Caller bounds i < count.
  return t.events[(t.head+CAP-t.count+i)%CAP];
}
inline const Trace* choose(const Trace& rtc,const Trace& flash,uint32_t previousBoot) {
  bool r=valid(rtc)&&rtc.started&&rtc.boot==previousBoot;
  bool f=valid(flash)&&flash.started&&flash.boot==previousBoot;
  if(r&&(!f||int32_t(rtc.uptimeMs-flash.uptimeMs)>=0))return &rtc;
  return f?&flash:nullptr;
}
// A dirty boot never starts BLE automatically. Human must wait, then use
// two distinct BACK presses. The persistent dirty bit is NOT cleared here.
enum GateResult { GATE_WAIT, GATE_ARM, GATE_ALLOW };
struct Gate {
  bool dirtyBoot=false, armed=false;
  uint32_t bootAt=0, armedAt=0;
  void reset(bool dirty,uint32_t now) { dirtyBoot=dirty;armed=false;bootAt=now;armedAt=0; }
  GateResult press(uint32_t now) {
    if(!dirtyBoot)return GATE_ALLOW;
    if(uint32_t(now-bootAt)<60000UL)return GATE_WAIT;
    if(!armed||uint32_t(now-armedAt)>15000UL) {
      armed=true;armedAt=now;return GATE_ARM;
    }
    armed=false;dirtyBoot=false;return GATE_ALLOW;
  }
};
}
