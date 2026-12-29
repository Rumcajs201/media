#pragma once
#include <stdint.h>
namespace tbgatt {
enum Kind : uint8_t { NONE=0, FIFO, CREDIT, CLOSE };
constexpr uint32_t SOFT_MS=5000, HARD_MS=35000;
constexpr int32_t CREDIT_LIMIT=4096; // experimental stop threshold, NOT ITS protocol maximum
enum class Wait : uint8_t { Idle, Pending, Soft, Hard, Done };
struct Outcome { Kind kind; uint16_t code; int status; uint32_t elapsed; bool late; };
// All access serialized by caller; no BLE, allocation, or hardware dependency.
struct Guard {
  uint32_t seq=0, started=0;
  uint16_t conn=0, code=0;
  Kind kind=NONE;
  bool complete=false, soft=false, hard=false;
  int status=0;
  bool busy() const { return kind!=NONE; }
  uint32_t begin(Kind k,uint16_t c,uint16_t v,uint32_t now) {
    if (busy() || k==NONE) return 0;
    if (++seq==0) ++seq;
    kind=k;conn=c;code=v;started=now;complete=soft=hard=false;status=0;
    return seq;
  }
  bool finish(uint32_t ticket,uint16_t c,int rc) {
    if(!busy()||complete||ticket!=seq||conn!=c)return false;
    status=rc;complete=true;return true;
  }
  Wait poll(uint32_t now,Outcome& out) {
    if(!busy())return Wait::Idle;
    uint32_t elapsed=now-started;
    if(complete) {out={kind,code,status,elapsed,soft||elapsed>=SOFT_MS};kind=NONE;return Wait::Done;}
    if(elapsed>=HARD_MS&&!hard){hard=soft=true;return Wait::Hard;}
    if(elapsed>=SOFT_MS&&!soft){soft=true;return Wait::Soft;}
    return Wait::Pending;
  }
  void abandon() {kind=NONE;complete=false;}
};
inline bool creditWithinBudget(int32_t balance) {return balance>=0 && balance<=CREDIT_LIMIT;}
}
