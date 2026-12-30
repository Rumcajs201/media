#pragma once
#include <stdint.h>
#include <stddef.h>

namespace tbodo {
constexpr uint32_t INTERVAL_MS = 15UL * 60UL * 1000UL;
constexpr uint32_t RESPONSE_TIMEOUT_MS = 3500UL;
constexpr uint32_t CREDIT_TIMEOUT_MS = 10000UL;
constexpr uint8_t REQUEST[] = {0x80,0xEE,0xF0,0x03,0x22,0xF9,0x12,0x8E};

// All timing is based on unsigned millis() differences, including wrap.
class Schedule {
  bool have_ = false, waiting_ = false, stopped_ = true;
  uint32_t receivedAt_ = 0;
public:
  void reset() { have_=false; waiting_=false; stopped_=false; receivedAt_=0; }
  bool due(uint32_t now) const {
    return !stopped_ && !waiting_ && (!have_ || uint32_t(now-receivedAt_) >= INTERVAL_MS);
  }
  bool begin(uint32_t now) {
    if (!due(now)) return false;
    waiting_=true; return true;
  }
  bool accept(uint32_t now) {
    if (!waiting_ || stopped_) return false;
    have_=true; waiting_=false; receivedAt_=now; return true;
  }
  void stop() { stopped_=true; waiting_=false; }
  bool waiting() const { return waiting_; }
  uint32_t secondsLeft(uint32_t now) const {
    if (!have_ || stopped_ || waiting_) return 0;
    uint32_t elapsed=now-receivedAt_;
    return elapsed>=INTERVAL_MS ? 0 : (INTERVAL_MS-elapsed+999UL)/1000UL;
  }
};

inline bool allowedRequest(const uint8_t* data, size_t size) {
  if (!data || size != sizeof(REQUEST)) return false;
  for (size_t i=0;i<size;++i) if (data[i]!=REQUEST[i]) return false;
  return true;
}

enum class Reply { Valid, Negative, Invalid, Unexpected };
inline uint8_t checksum(const uint8_t* data, size_t n) {
  uint8_t sum=0;
  for(size_t i=0;i<n;++i) sum=uint8_t(sum+data[i]);
  return sum;
}

// Proven raw UDS and single-packet KWP formats from the previous firmware.
// Exact lengths and checksum prevent extra or corrupted data being used.
// Do not interpret a response to any other DID as odometer data.
inline Reply parse(const uint8_t* data, size_t size, uint32_t& raw) {
  if (!data || !size) return Reply::Invalid;
  if (data[0]==0x80) {
    if (size<6 || size!=size_t(data[3])+5U ||
        checksum(data,size-1)!=data[size-1]) return Reply::Invalid;
    size=data[3]; data+=4;
  }
  if (size==3 && data[0]==0x7F && data[1]==0x22) return Reply::Negative;
  if (size<3) return Reply::Invalid;
  if (data[0]!=0x62 || data[1]!=0xF9 || data[2]!=0x12) return Reply::Unexpected;
  if (size!=7 || data[3]>=0xFB) return Reply::Invalid;
  raw=(uint32_t(data[3])<<24)|(uint32_t(data[4])<<16)|
      (uint32_t(data[5])<<8)|uint32_t(data[6]);
  return Reply::Valid;
}
}
