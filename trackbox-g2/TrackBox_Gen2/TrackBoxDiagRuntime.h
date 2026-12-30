#pragma once
// Included after the existing global BLE variables and showMessage().
using namespace tbflight;
RTC_NOINIT_ATTR static Trace diagRtc;
static Trace diagFlash, diagArchived;
static Preferences diagPrefs;
static Gate diagGate;
static bool diagStorageOk=false, diagArchiveValid=false, diagRunActive=false;
static bool diagManualPermit=false, diagDirty=false, diagPriorDirty=false;
static uint32_t diagBootCount=0, diagLastCheckpoint=0, diagLastHeartbeat=0;
static int32_t diagBootReason=0;
static uint16_t diagPage=0;
struct BootNote {uint32_t boot;int32_t reason;uint8_t dirty;uint8_t reserved[3];};
static BootNote bootNotes[8]{};
static uint8_t bootNoteCount=0;

static const char* resetLabel(int32_t r) {
  switch(r) {
    case ESP_RST_POWERON: return "POWER";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT WDT";
    case ESP_RST_TASK_WDT: return "TASK WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "SLEEP";
    default: return "OTHER";
  }
}
static const char* eventName(uint8_t k) {
  switch(k) {
    case EV_BOOT:return "BOOT"; case EV_MANUAL:return "BACK";
    case EV_SCAN_BEGIN:return "SCAN"; case EV_SCAN_RESULT:return "SCANR";
    case EV_CONNECT_BEGIN:return "CON"; case EV_CONNECT_RESULT:return "CONR";
    case EV_SECURE_BEGIN:return "SEC"; case EV_SECURE_RESULT:return "SECR";
    case EV_ITS_SETUP:return "ITS"; case EV_TX_BEGIN:return "TX";
    case EV_TX_RESULT:return "TXR"; case EV_RX_FRAME:return "RX";
    case EV_CREDIT_RX:return "CR+"; case EV_CREDIT_TX:return "CR>";
    case EV_CREDIT_RESULT:return "CRR"; case EV_CLOSE_BEGIN:return "CLOSE";
    case EV_CLOSE_WRITE:return "FF"; case EV_GAP_CMD:return "GAP>";
    case EV_GAP_EVENT:return "GAP"; case EV_FAULT:return "FAULT";
    case EV_TIMEOUT:return "TIME"; case EV_HEAP_SAMPLE:return "HEAP";
    default:return "?";
  }
}
static bool diagRead(const char* key, Trace& t) {
  memset(&t,0,sizeof(t));
  return diagPrefs.getBytesLength(key)==sizeof(t) &&
    diagPrefs.getBytes(key,&t,sizeof(t))==sizeof(t) && valid(t);
}
static bool diagWrite(const char* key,const Trace& t) {
  if(!diagStorageOk)return false;
  if(diagPrefs.putBytes(key,&t,sizeof(t))!=sizeof(t)){
    diagStorageOk=false;
    Serial.println("REC NVS write failed: no further BLE start");
    return false;
  }
  return true;
}
static void diagLog(uint8_t kind,uint16_t code=0,uint16_t aux=0) {
  if(diagRtc.magic!=MAGIC)return;
  uint8_t q; portENTER_CRITICAL(&rxMux);q=rxCount;portEXIT_CRITICAL(&rxMux);
  const uint8_t flags=(transportConfigured?1:0)|(diagnosticsPaused?2:0)|
    (bleGapDisconnectSeen?4:0)|(bleClosePending?8:0)|(speedValid?16:0);
  if(kind==EV_TX_BEGIN)diagRtc.lastTx=code;
  if(kind==EV_RX_FRAME && (code>=0xF000 || code==0xC1 || (code&0xFF00)==0x7F00))diagRtc.lastRx=code;
  if(kind==EV_GAP_EVENT)diagRtc.gapReason=bleLastGapReason;
  diagRtc.closeResult=(uint8_t)itsCloseResult;
  Event e{millis(),(int32_t)tachoCredits,code,aux,kind,(uint8_t)state,q,flags};
  add(diagRtc,e);
}
static void diagReason(const char* reason) {
  if(diagRtc.magic!=MAGIC)return;
  snprintf(diagRtc.reason,sizeof(diagRtc.reason),"%s",reason?reason:"");
  seal(diagRtc);
}
static void diagDump(const Trace& t) {
  if(!valid(t))return;
  Serial.printf("REC 27.15 boot=%lu startReset=%ld endReset=%ld uptime=%lu ms source=%u reason=%s lastTX=%04X lastRX=%04X GAP=%ld ITS=%u minHeap=%lu\n",
    (unsigned long)t.boot,(long)t.bootReason,(long)t.endResetReason,(unsigned long)t.uptimeMs,
    t.source,t.reason,(unsigned)t.lastTx,(unsigned)t.lastRx,(long)t.gapReason,t.closeResult,(unsigned long)t.minHeap);
  for(uint16_t i=0;i<t.count;i++){
    const Event& e=at(t,i);
    Serial.printf("REC %lu %s %04X aux=%u st=%u cr=%ld q=%u flags=%02X\n",
      (unsigned long)e.ms,eventName(e.kind),(unsigned)e.code,(unsigned)e.aux,e.state,
      (long)e.credits,e.fifo,e.flags);
  }
}
static void diagBoot() {
  diagBootReason=(int32_t)esp_reset_reason();
  diagStorageOk=diagPrefs.begin("tb27diag",false);
  uint32_t oldBoot=0;
  if(diagStorageOk) {
    oldBoot=diagPrefs.getUInt("boots",0);
    diagDirty=diagPrefs.getBool("dirty",false);
    diagArchiveValid=diagRead("last",diagArchived);
    diagRead("live",diagFlash);
    // Preserve previous incident on an idle reboot. Only a trace that
    // belongs to the previous boot AND had a manually started session qualifies.
    const Trace* prior=diagDirty?choose(diagRtc,diagFlash,oldBoot):nullptr;
    if(prior && !(diagArchiveValid && diagArchived.boot==oldBoot && diagArchived.started &&
         int32_t(diagArchived.uptimeMs-prior->uptimeMs)>=0)){
      bool fromRtc=(prior==&diagRtc);
      Trace archive=*prior;
      archive.source=fromRtc?1:2;
      archive.endResetReason=diagBootReason;
      if(!archive.reason[0])snprintf(archive.reason,sizeof(archive.reason),"RESET W SESJI");
      seal(archive);
      if(diagWrite("last",archive)){
        diagArchived=archive;diagArchiveValid=true;
      }
    }
  }
  diagBootCount=oldBoot+1; if(!diagBootCount)diagBootCount=1;
  if(diagStorageOk && diagPrefs.putUInt("boots",diagBootCount)!=sizeof(uint32_t))diagStorageOk=false;
  diagPriorDirty=diagDirty;
  if(diagStorageOk) {
    constexpr size_t bytes=sizeof(bootNotes);
    if(diagPrefs.getBytesLength("boots8")==bytes &&
       diagPrefs.getBytes("boots8",bootNotes,bytes)==bytes) {
      for(uint8_t i=0;i<8;i++)if(bootNotes[i].boot)bootNoteCount++;
    }
    for(int i=7;i>0;i--)bootNotes[i]=bootNotes[i-1];
    bootNotes[0]={diagBootCount,diagBootReason,(uint8_t)diagDirty,{0,0,0}};
    if(bootNoteCount<8)bootNoteCount++;
    if(diagPrefs.putBytes("boots8",bootNotes,bytes)!=bytes)diagStorageOk=false;
    for(uint8_t i=0;i<bootNoteCount;i++)
      Serial.printf("REC BOOT HISTORY boot=%lu reset=%ld (%s) dirty=%u\n",
        (unsigned long)bootNotes[i].boot,(long)bootNotes[i].reason,
        resetLabel(bootNotes[i].reason),bootNotes[i].dirty);
  }
  diagGate.reset(diagDirty,millis());
  initialize(diagRtc,diagBootCount,diagBootReason);
  diagRtc.freeHeap=esp_get_free_heap_size();
  diagRtc.minHeap=esp_get_minimum_free_heap_size();
  diagLog(EV_BOOT,(uint16_t)diagBootReason);
  Serial.printf("REC boot=%lu reset=%ld (%s) dirty=%d NVS=%d\n",
    (unsigned long)diagBootCount,(long)diagBootReason,resetLabel(diagBootReason),diagDirty,diagStorageOk);
  if(diagArchiveValid)diagDump(diagArchived);
}
static bool diagSetDirty(bool value) {
  if(!diagStorageOk)return false;
  if(diagDirty==value)return true;
  if(diagPrefs.putBool("dirty",value)!=1) {
    diagStorageOk=false;return false;
  }
  diagDirty=value;return true;
}
static bool diagStart() {
  // Must happen before scan or connect, never from setup.
  if(!diagManualPermit || !diagStorageOk)return false;
  diagManualPermit=false;
  diagPriorDirty=diagDirty;
  if(!diagSetDirty(true))return false;
  initialize(diagRtc,diagBootCount,diagBootReason);
  diagRtc.started=1;diagRunActive=true;diagPage=0;
  diagRtc.freeHeap=esp_get_free_heap_size();
  diagRtc.minHeap=esp_get_minimum_free_heap_size();
  diagLog(EV_MANUAL);
  diagLastCheckpoint=diagLastHeartbeat=millis();
  // Initial durable checkpoint: a crash during pairing is not an empty log.
  if(!diagWrite("live",diagRtc)){diagRunActive=false;return false;}
  return true;
}
static void diagFinish(bool clean,bool preserveEarlier=false) {
  if(!diagRunActive)return;
  diagRunActive=false;
  diagRtc.freeHeap=esp_get_free_heap_size();
  diagRtc.minHeap=esp_get_minimum_free_heap_size();
  diagRtc.source=0;seal(diagRtc);
  if(!preserveEarlier && (!clean || strcmp(diagRtc.reason,"EV_MANUAL BACK")!=0)) {
    // On a controlled fault keep the full latest snapshot in NVS, including
    // result of the actual GAP event. Do not overwrite an earlier incident on idle boot.
    if(diagWrite("last",diagRtc)) {diagArchived=diagRtc;diagArchiveValid=true;}
  }
  if(clean) {
    // "Clean" means local ATT/GAP sequence, NOT independent remote release.
    if(!diagSetDirty(false))Serial.println("REC cannot clear persistent dirty marker");
  }
  if(diagArchiveValid)diagDump(diagArchived);
}
static void diagRecorderService() {
  if(!diagRunActive)return;
  const uint32_t now=millis();
  if(now-diagLastHeartbeat>=5000UL) {
    diagLastHeartbeat=now;
    diagRtc.freeHeap=esp_get_free_heap_size();
    diagRtc.minHeap=esp_get_minimum_free_heap_size();
    diagLog(EV_HEAP_SAMPLE);
  }
  // Flash is never touched in BLE callbacks or on each packet.
  // Wait until application idle to avoid a flash write while awaiting a response.
  if(!diagnosticsPaused && transportConfigured && state==ST_ODOMETER_OK &&
      now-diagLastCheckpoint>=CHECKPOINT_MS) {
    diagLastCheckpoint=now;diagWrite("live",diagRtc);
  }
}
static void diagShowIdle() {
  showMessage("REC 27.15",String("BOOT ")+diagBootCount+" "+resetLabel(diagBootReason),
    !diagStorageOk?"NVS BLAD - STOP":diagDirty?"Sesja niezamknieta":"BLE czeka na BACK",
    "CONF = LOG",!diagStorageOk?"Nie lacz":diagDirty?"BACK po 60s":"BACK na postoju");
}
static void diagShowLog() {
  const Trace& t=diagArchiveValid?diagArchived:diagRtc;
  if(!valid(t) || !t.started) {
    showMessage("REC 27.15",String("BOOT ")+diagBootCount+" "+resetLabel(diagBootReason),
      "Brak zapisu sesji",diagDirty?"Sesja niezamknieta":"BLE nieaktywny","BACK na postoju");
    return;
  }
  const uint16_t eventPages=(t.count+2)/3;
  const uint16_t pages=3+eventPages+(bootNoteCount+2)/3;
  uint16_t page=diagPage++%pages;
  if(page==0) {
    char l1[40],l2[32],l3[24];
    snprintf(l1,sizeof(l1),"BOOT %lu R:%ld",(unsigned long)diagBootCount,(long)diagBootReason);
    snprintf(l2,sizeof(l2),"UP:%lus SRC:%s",(unsigned long)(t.uptimeMs/1000),t.source==1?"RTC":t.source==2?"NVS":"STOP");
    snprintf(l3,sizeof(l3),"TX:%04X RX:%04X",(unsigned)t.lastTx,(unsigned)t.lastRx);
    showMessage("REC 27.15 LOG",l1,l2,l3,"CONF = dalej");
    diagDump(t);
  } else if(page==1) {
    char l2[24],l3[24],l4[24];
    snprintf(l2,sizeof(l2),"GAP:%ld ITS:%u",(long)t.gapReason,t.closeResult);
    int32_t cr=t.count?at(t,t.count-1).credits:0;
    unsigned q=t.count?at(t,t.count-1).fifo:0;
    snprintf(l3,sizeof(l3),"CR:%ld Q:%u",(long)cr,q);
    snprintf(l4,sizeof(l4),"MIN HEAP:%lu",(unsigned long)t.minHeap);
    String why(t.reason);
    showMessage("REC OSTATNI BLAD",why.substring(0,21),l2,l3,l4);
  } else if(page==2+eventPages) {
    showMessage("REC RESET ARCHIWUM",String("BOOT SESJI:")+t.boot,
      String("START:")+resetLabel(t.bootReason),
      String("KONIEC:")+(t.endResetReason<0?"BRAK":resetLabel(t.endResetReason)),"CONF=dalej");
  } else if(page>2+eventPages) {
    char lines[3][23]={{0}};
    for(uint8_t j=0;j<3;j++) {
      uint16_t idx=(page-3-eventPages)*3+j;
      if(idx>=bootNoteCount)break;
      snprintf(lines[j],sizeof(lines[j]),"%lu R:%u D:%u",(unsigned long)bootNotes[idx].boot,
        (unsigned)(uint8_t)bootNotes[idx].reason,(unsigned)(bootNotes[idx].dirty!=0));
    }
    showMessage("REC RESTARTY",lines[0],lines[1],lines[2],"CONF=dalej");
  } else {
    char lines[3][23]={{0}};
    for(uint16_t j=0;j<3;j++){
      int32_t idx=(int32_t)t.count-1-(page-2)*3-j;
      if(idx<0)break;
      const Event& e=at(t,(uint16_t)idx);
      if(e.kind==EV_TX_RESULT||e.kind==EV_CREDIT_RESULT||e.kind==EV_CLOSE_WRITE||e.kind==EV_SECURE_RESULT)
        snprintf(lines[j],sizeof(lines[j]),"%lus %s %04X/%04X",(unsigned long)(e.ms/1000),eventName(e.kind),e.code,e.aux);
      else snprintf(lines[j],sizeof(lines[j]),"%lus %s %04X",(unsigned long)(e.ms/1000),eventName(e.kind),e.code);
    }
    showMessage("REC ZDARZENIA",lines[0],lines[1],lines[2],"CONF = dalej");
  }
}
static bool diagPermitBack() {
  if(!diagStorageOk){diagShowIdle();return false;}
  GateResult result=diagGate.press(millis());
  if(result==GATE_WAIT) {
    showMessage("REC BLOKADA","Po przerwaniu sesji","Odczekaj 60 sekund","Sprawdz BT na postoju");
    return false;
  }
  if(result==GATE_ARM) {
    showMessage("REC ODBLOKUJ","BT tacho widoczny?","Jesli TAK: BACK","Drugi BACK do 15s");
    return false;
  }
  diagManualPermit=true;return true;
}
// Extract command/response identity only. Never store speed, odometer,
// card IDs, passkeys or raw payloads in recorder.
static uint16_t diagFrameCode(const uint8_t* data,size_t len,bool tx) {
  if(!data||!len)return 0;
  if(!tx&&len>=2&&data[0]==1&&data[1]==1){data+=2;len-=2;}
  size_t sid=(len>=5&&data[0]==0x80)?4:0;
  if(sid>=len)return 0;
  if((data[sid]==0x22||data[sid]==0x62)&&len>=sid+3)
    return (uint16_t(data[sid+1])<<8)|data[sid+2];
  if(data[sid]==0x7F && len>=sid+3)return 0x7F00|data[sid+2];
  // StartCommunication KWP uses format 0x81 and SID offset 3.
  if(tx&&len>=4&&data[0]==0x81)return data[3];
  return data[sid];
}

