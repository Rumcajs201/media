#include <cassert>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <map>
#include <string>
#include <vector>
#include "../TrackBox_Gen2/TrackBoxFlightRecorder.h"

#define RTC_NOINIT_ATTR
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
static uint32_t fakeTime=0;
uint32_t millis(){return fakeTime;}
enum {ESP_RST_POWERON=1,ESP_RST_EXT,ESP_RST_SW,ESP_RST_PANIC,ESP_RST_INT_WDT,
      ESP_RST_TASK_WDT,ESP_RST_WDT,ESP_RST_DEEPSLEEP,ESP_RST_BROWNOUT};
static int resetReason=ESP_RST_POWERON;
int esp_reset_reason(){return resetReason;}
uint32_t esp_get_free_heap_size(){return 90000;}
uint32_t esp_get_minimum_free_heap_size(){return 80000;}
struct SerialType {
  template<class... T>void printf(const char*,T...) {}
  void println(const char*){}
} Serial;
class String {
  std::string s;
 public:
  String(const char* v=""):s(v){}
  String(std::string v):s(v){}
  String substring(size_t a,size_t b)const{return s.substr(a,b-a);}
  String operator+(const char* v)const{return s+v;}
  String operator+(uint32_t v)const{return s+std::to_string(v);}
};
void showMessage(const char*,const String& = "",const String& = "",
                 const String& = "",const String& = ""){}
class Preferences {
 public:
  static inline std::map<std::string,std::vector<uint8_t>> db;
  static inline bool failing=false;
  static inline unsigned writes=0;
  bool begin(const char*,bool){return !failing;}
  size_t getBytesLength(const char* key){return db.count(key)?db[key].size():0;}
  size_t getBytes(const char* key,void* p,size_t n){
    if(!db.count(key)||db[key].size()!=n)return 0;
    memcpy(p,db[key].data(),n);return n;
  }
  size_t putBytes(const char* key,const void* p,size_t n){
    if(failing)return 0;
    auto b=static_cast<const uint8_t*>(p);db[key]={b,b+n};++writes;return n;
  }
  uint32_t getUInt(const char* key,uint32_t fallback){
    uint32_t v;return getBytes(key,&v,sizeof(v))==sizeof(v)?v:fallback;
  }
  size_t putUInt(const char* key,uint32_t v){return putBytes(key,&v,sizeof(v));}
  bool getBool(const char* key,bool fallback){
    uint8_t v;return getBytes(key,&v,1)==1?bool(v):fallback;
  }
  size_t putBool(const char* key,bool v){uint8_t n=v;return putBytes(key,&n,1);}
};
bool transportConfigured=false,diagnosticsPaused=true,bleGapDisconnectSeen=false,
     bleClosePending=false,speedValid=false;
int32_t tachoCredits=1,bleLastGapReason=-1;
uint8_t rxCount=0,itsCloseResult=0;
int rxMux=0;
enum { ST_ERROR=1,ST_ODOMETER_OK,ST_WAIT_SPEED };
int state=ST_ERROR;
#include "../TrackBox_Gen2/TrackBoxDiagRuntime.h"

void reboot(int reason,bool powerOff=false) {
  if(powerOff)memset(&diagRtc,0,sizeof(diagRtc));
  diagStorageOk=false;diagRunActive=false;diagManualPermit=false;diagArchiveValid=false;
  diagPage=0;transportConfigured=false;diagnosticsPaused=true;state=ST_ERROR;
  fakeTime=0;resetReason=reason;
  diagBoot();
}
int main(){
  Trace t{};initialize(t,1,2);
  assert(valid(t));
  for(unsigned i=0;i<CAP+10;++i)add(t,Event{i,7,uint16_t(i),0,EV_TX_BEGIN,0,0,0});
  assert(valid(t)&&t.count==CAP&&at(t,0).ms==10&&at(t,CAP-1).ms==CAP+9);
  t.events[t.head].code^=1;assert(!valid(t));
  std::cout<<"PASS ring wrap + corruption rejection\n";
  // Test wrap-safe manual guard and expiration.
  Gate gate;gate.reset(true,UINT32_MAX-100);
  assert(gate.press(50)==GATE_WAIT);
  assert(gate.press(59900)==GATE_ARM);
  assert(gate.press(75901)==GATE_ARM);
  assert(gate.press(76000)==GATE_ALLOW);
  std::cout<<"PASS dirty boot wait + two distinct manual presses + expiration\n";
  reboot(ESP_RST_POWERON,true);
  assert(diagBootCount==1&&!diagDirty&&!diagStart());
  assert(diagPermitBack()&&diagStart()&&diagDirty&&diagPrefs.getBool("dirty",false));
  assert(diagRead("live",diagFlash)&&diagFlash.started);
  unsigned writes=Preferences::writes;
  fakeTime=1000;diagLog(EV_TX_BEGIN,0xF902);
  fakeTime=1100;diagLog(EV_RX_FRAME,0xF902);
  assert(Preferences::writes==writes&&diagRtc.lastTx==0xF902);
  std::cout<<"PASS explicit start persists dirty + checkpoint before connection, no flash per packet\n";
  reboot(ESP_RST_PANIC);
  assert(diagBootCount==2&&diagDirty&&diagArchiveValid&&diagArchived.source==1&&
         diagArchived.lastTx==0xF902&&diagArchived.endResetReason==ESP_RST_PANIC);
  assert(!diagPermitBack()&&!diagStart());
  fakeTime=60000;assert(!diagPermitBack());fakeTime=61000;
  assert(diagPermitBack()&&diagStart());
  std::cout<<"PASS warm reset preserves recent trace and blocks automatic reconnect\n";
  // A stable idle application allows bounded flash checkpoints.
  fakeTime=122000;state=ST_ODOMETER_OK;transportConfigured=true;diagnosticsPaused=false;
  diagLog(EV_TX_BEGIN,0xF912);diagRecorderService();
  assert(diagRead("live",diagFlash)&&diagFlash.lastTx==0xF912);
  reboot(ESP_RST_POWERON,true);
  assert(diagBootCount==3&&diagArchiveValid&&diagArchived.source==2&&diagArchived.lastTx==0xF912&&diagDirty);
  std::cout<<"PASS hard power loss recovers last NVS checkpoint\n";
  // Idle reboots may not replace the original fault with an empty trace.
  reboot(ESP_RST_SW,true);assert(diagArchived.lastTx==0xF912&&diagArchived.source==2);
  std::cout<<"PASS idle reboot preserves previous incident\n";
  fakeTime=60000;assert(!diagPermitBack());fakeTime=61000;assert(diagPermitBack()&&diagStart());
  fakeTime=62000;diagLog(EV_TX_BEGIN,0xF90B);diagReason("GAP");diagLog(EV_FAULT);diagFinish(false);
  assert(diagArchiveValid&&diagArchived.lastTx==0xF90B&&diagDirty);
  reboot(ESP_RST_POWERON,true);assert(diagArchived.lastTx==0xF90B);
  std::cout<<"PASS stored fault wins over older periodic checkpoint\n";
  fakeTime=60000;assert(!diagPermitBack());fakeTime=61000;assert(diagPermitBack()&&diagStart());
  diagReason("MANUAL BACK");diagFinish(true);assert(!diagDirty&&!diagPrefs.getBool("dirty",true));
  std::cout<<"PASS clean local close clears marker\n";
  reboot(ESP_RST_SW,true);
  Preferences::failing=true;
  assert(diagPermitBack()&&!diagStart()&&!diagStorageOk);
  std::cout<<"PASS NVS write failure fails closed\n";
  uint8_t tx[]={0x80,0xEE,0xF0,3,0x22,0xF9,2,0};
  uint8_t rx[]={1,1,0x62,0xF9,0x12,0,0,0,0};
  assert(diagFrameCode(tx,sizeof(tx),true)==0xF902&&diagFrameCode(rx,sizeof(rx),false)==0xF912);
  diagShowLog();
  std::cout<<"PASS DID identity without payload\n";
}
