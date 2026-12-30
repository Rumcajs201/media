#pragma once
#include <stdint.h>
#include <stddef.h>

namespace tbodo {
constexpr uint32_t INTERVAL_MS = 15UL * 60UL * 1000UL;
constexpr uint32_t RESPONSE_TIMEOUT_MS = 3500UL;
constexpr uint32_t CREDIT_TIMEOUT_MS = 10000UL;
// Appendix 8 StartCommunication: exactly once, before any F912.
constexpr uint32_t START_TIMEOUT_MS = 3500UL;
constexpr uint32_t START_SETTLE_MS = 150UL;
constexpr uint32_t ITS_SETTLE_MS = 700UL;
constexpr uint8_t START_REQUEST[] = {0x81,0xEE,0xF0,0x81,0xE0};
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

// One startup handshake per manually initiated connection. No fallback,
// and no additional start request in the same session, even after timeout.
class Startup {
  enum class Phase { Stopped, Fresh, Awaiting, Confirmed };
  Phase phase_ = Phase::Stopped;
  uint32_t confirmedAt_ = 0;
public:
  void reset() { phase_=Phase::Fresh; confirmedAt_=0; }
  bool mayStart() const { return phase_==Phase::Fresh; }
  bool begin() {
    if(!mayStart())return false;
    phase_=Phase::Awaiting; return true;
  }
  bool waiting() const { return phase_==Phase::Awaiting; }
  bool accept(uint32_t now) {
    if(!waiting())return false;
    phase_=Phase::Confirmed; confirmedAt_=now; return true;
  }
  bool ready(uint32_t now) const {
    return phase_==Phase::Confirmed && uint32_t(now-confirmedAt_)>=START_SETTLE_MS;
  }
  void stop() { phase_=Phase::Stopped; }
};

inline bool allowedStartRequest(const uint8_t* data,size_t size) {
  if(!data || size!=sizeof(START_REQUEST))return false;
  for(size_t i=0;i<size;++i)if(data[i]!=START_REQUEST[i])return false;
  return true;
}

// These flags are observed in the actual connection, not inferred from
// an API returning success. No diagnostic data on an insecure link.
inline bool securityOk(bool encrypted,bool authenticated,bool bonded,uint8_t keySize) {
  return encrypted && authenticated && bonded && keySize==16;
}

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

// Appendix 8 positive response C1, with the prescribed key bytes.
// Accept raw or exact KWP frame using the established physical addresses.
inline bool parseStart(const uint8_t* data,size_t size) {
  if(!data || !size)return false;
  if(data[0]==0x80) {
    if(size!=8 || data[1]!=0xF0 || data[2]!=0xEE ||
       data[3]!=3 || checksum(data,7)!=data[7])return false;
    data+=4;size=3;
  }
  return size==3 && data[0]==0xC1 && data[1]==0xEA && data[2]==0x8F;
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
