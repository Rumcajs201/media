#include <Arduino.h>
#include <esp_random.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <NimBLEDevice.h>
#include <esp_ota_ops.h>
#include <sys/time.h>
#include <time.h>
#include <stdlib.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_attr.h>
#include "TrackBoxFlightRecorder.h"
#include "TrackBoxGattGuard.h"
#include "TrackBoxOdoOnly.h"
#include "host/ble_gatt.h"

// Parsed by GitHub Actions only; intentionally not used at runtime.
static const char* TB_FW_VERSION =
  "2026.12.30.27.15-INIT-SEC-F912-15MIN-TEST";

// ============================================================
// TrackBox Gen2 - Stoneridge SE5000 diagnostic tester
// ESP32-S3 + SH1106 128x64
//
// TEST:
//   BLE -> SE5000
//   Diagnostics Service
//   FIFO + Credits
//   ReadDataByIdentifier F912
//   HighResolutionTotalVehicleDistance
//
// F912 = 4 bytes
// 1 bit = 5 m = 0.005 km
// ============================================================


// ============================================================
// PINOUT - USTALONY, NIE ZMIENIAMY
// ============================================================

#define PIN_CONFIRM   38
#define PIN_SDA       39
#define PIN_SCL       40
#define PIN_ENC_PUSH  41
#define PIN_ENC_A     42
#define PIN_ENC_B      2
#define PIN_BACK       1


// ============================================================
// OLED
// ============================================================

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(
  U8G2_R0,
  U8X8_PIN_NONE
);


// ============================================================
// BLE
// ============================================================

static const char* LOCAL_NAME =
  "TrackBox-G2-Rumcajs";

static const char* TACHO_PREFIX =
  "SE5000-";


// Download service - ten UUID widzielismy juz w reklamie SE5000
static const char* UUID_DOWNLOAD_SERVICE =
  "eef90782-55dd-4388-b80b-695aba7a69b5";


// Oficjalna usluga diagnostyczna Smart Tacho V2
static const char* UUID_DIAG_SERVICE =
  "fa213def-aef4-475c-bcea-0a8d69073efc";

// Diagnostics FIFO
static const char* UUID_DIAG_FIFO =
  "e413960c-75ba-4ca9-8a67-99bc052a1b13";

// Diagnostics Credits
static const char* UUID_DIAG_CREDITS =
  "e168d1a6-304f-42b4-ab96-4cd1d4efebd9";


// ============================================================
// KWP / DIAGNOSTYKA
// ============================================================

// Fizyczny adres VU wg Appendix 8
static const uint8_t VU_ADDRESS = 0xEE;

// Tester address.
// F0 jest uzywany w oficjalnych przykladach.
// VU powinien odpowiadac na dowolny adres testera.
static const uint8_t TESTER_ADDRESS = 0xF0;


// ReadDataByIdentifier
static const uint8_t SID_READ_DATA = 0x22;

// Positive response
static const uint8_t SID_READ_DATA_POS = 0x62;

// Negative response
static const uint8_t SID_NEGATIVE = 0x7F;


// F912
static const uint16_t DID_ODOMETER = 0xF912;
static const uint16_t DID_SPEED = 0xF902; // ISO 16844-7: 2 bytes / 256 km/h


// ============================================================
// BLE OBIEKTY
// ============================================================

NimBLEClient* client = nullptr;

NimBLERemoteService* diagService = nullptr;
NimBLERemoteCharacteristic* diagFifo = nullptr;
NimBLERemoteCharacteristic* diagCredits = nullptr;


// ============================================================
// STAN
// ============================================================

enum State
{
  ST_BOOT,
  ST_SCAN,
  ST_CONNECT,
  ST_SECURITY,
  ST_DIAG_SETUP,
  ST_DIAG_READY,
  ST_WAIT_ODOMETER,
  ST_WAIT_STARTCOMM,
  ST_ODOMETER_OK,
  ST_WAIT_SPEED,
  ST_WAIT_TIME,
  ST_WAIT_DAILY,
  ST_WAIT_REST,
  ST_ERROR
};

State state = ST_BOOT;


// ============================================================
// TACHOGRAF
// ============================================================

String tachoName = "";
String tachoAddress = "";

uint8_t tachoAddressType = 0;

// Scan diagnostics and explicit ESP bond-reset availability.
bool scanNotFound = false;
bool blePairingFailed = false;
uint32_t lastScanElapsedMs = 0;
uint32_t lastScanDevices = 0;
uint8_t lastScanRounds = 0;

volatile int tachoCredits = 0;

bool transportConfigured = false;
bool itsOpenAttempted = false; // set before first credits write
bool itsPeerClosed = false;
uint32_t creditWaitStartedMs = 0;
bool creditWaitActive = false;
bool firstReadSent = false;

bool fallbackStartCommUsed = false;


// ============================================================
// ODOMETER
// ============================================================

uint32_t odometerRaw = 0;
double odometerKm = 0.0;

uint8_t lastOdoBytes[4] =
{
  0, 0, 0, 0
};


// ============================================================
// CZASY
// ============================================================

uint32_t requestStartMs = 0;

uint32_t diagReadyMs = 0;

bool retryOdometerPending = false;
uint32_t retryOdometerAt = 0;

// F902 is enabled only after F912 succeeds; disable on errors.
static const uint32_t SPEED_POLL_MS = 3000;
static const uint32_t SPEED_TIMEOUT_MS = 2500;
// Retry F902 3 s after a timeout; keep the current BLE connection and F912.
static const uint32_t SPEED_RETRY_MS = 3000;
uint32_t speedRetryAt = 0;
bool speedRetryPending = false;
uint32_t speedRetryAttempts = 0;
static const uint32_t SPEED_STALE_MS = 6000;

// Prototype: one startup handshake, then F912 at 15-minute intervals.
// On any failure stop; never send StartCommunication as fallback.
static tbodo::Schedule odoSchedule;
static tbodo::Startup startup;
static uint32_t odoLastShownSec = UINT32_MAX;
static const uint32_t ODO_RETRY_MS = 6000;
static const uint32_t ODO_PERIODIC_TIMEOUT_MS = 3500;
uint32_t nextOdoRequestAt = 0;
bool periodicOdoInFlight = false;
bool hasOdometer = false;
bool speedPollingEnabled = false;
bool speedValid = false;
bool diagnosticsPaused = false;
bool expectedDisconnect = false;

// Controlled shutdown: never infer the remote has disconnected from the
// disconnect() return value. This code waits for the GAP onDisconnect callback.
static const uint32_t BLE_CLOSE_CONFIRM_TIMEOUT_MS = 10000UL;
static const uint32_t BLE_RECONNECT_COOLDOWN_MS = 60000UL;
static const uint32_t ITS_CLOSE_SETTLE_MS = 1000UL; // experimental, not an ITS ACK
enum ItsCloseResult { ITS_CLOSE_NONE, ITS_CLOSE_ATT_OK, ITS_CLOSE_PEER, ITS_CLOSE_FAILED };
ItsCloseResult itsCloseResult = ITS_CLOSE_NONE;
bool bleGapCommandPending = false;
bool bleCloseWriteStarted = false;
bool bleGapScheduled = false;
bool gattTransportFailed = false;
bool gattAwaitStackGap=false;
uint32_t gattStackGapAt=0;
uint32_t bleGapCommandAt = 0;
uint32_t nextManualAttemptAt = 0;
uint8_t failedConnectAttempts = 0;
volatile bool bleWasConnected = false;
volatile bool bleGapDisconnectSeen = false;
volatile uint32_t bleLastGapDisconnectMs = 0;
volatile int bleLastGapReason = -1;
bool bleClosePending = false;
bool bleCloseUnconfirmed = false;
uint32_t bleCloseStartedMs = 0;
bool speedTimedOut = false;
bool speedPayloadInvalid = false;
bool manualOdoPending = false;
bool speedStaleDrawn = false;
uint8_t speedLastNrc = 0;
uint16_t speedRaw = 0;
float speedKmh = 0.0f;
uint32_t speedLastOkMs = 0;
uint32_t nextSpeedRequestAt = 0;
uint32_t speedReplies = 0;

// Optional ISO 16844-7 DID F99A: driver 1 current daily driving minutes.
// Poll ONLY while a fresh tachograph speed sample is > 0 km/h;
// never more than once in 5 minutes and never while other DID is in flight.
// If unsupported, refused or timed out, disable F99A for this BLE session.
static const uint32_t DAILY_DRIVE_POLL_MS = 300000UL;
static const uint32_t DAILY_DRIVE_TIMEOUT_MS = 3500UL;
bool dailyDriveEnabled = false;
bool dailyDriveValid = false;
uint16_t dailyDriveMinutes = 0;
uint32_t nextDailyDriveAtMs = 0;
uint32_t dailyDriveTxCount = 0;
uint32_t dailyDriveRxCount = 0;

// F997 = end of last daily rest. On this SE5000 it matched the driver's
// tachograph work-start time on the tested day, but is not a separate work
// start record. Display its local HH:MM as a tentative START on the dashboard.
// Never loop F997. One auto read per secured BLE session after a settling
// interval, only when stationary; encoder PUSH remains a manual override.
static const uint32_t REST_PROBE_TIMEOUT_MS = 3500UL;
static const uint32_t REST_AUTO_SETTLE_MS = 20000UL;
static const int64_t REST_START_MAX_AGE_SEC = 18LL * 3600LL;
uint32_t restProbeDisplayUntilMs = 0;
bool restProbePending = false; // manual PUSH queued until diagnostics idle
bool restAutoAttempted = false;
bool restManualInFlight = false;
bool restStartValid = false;
char restStartLocalText[6] = "--:--";

// F902: grace for the original response, then one F912 proof-of-life.
static const uint32_t F902_PASSIVE_GRACE_MS = 1500UL;
uint32_t f902GraceUntilMs = 0;
bool f902HealthProbePending = false;
uint32_t f902TimeoutLastValidAgeMs = 0;
uint32_t traceF902TxOk = 0;
uint32_t traceF902RxOk = 0;
uint32_t traceF902Late = 0;
uint32_t traceF902ChecksumBad = 0;
uint32_t traceF902Unexpected = 0;
uint32_t traceF902LastRttMs = 0;
uint32_t traceF902MaxRttMs = 0;

// F90B TimeDate is queried independently, only when F902/F912 are idle.
// RTC holds local time while power remains on; no Wi-Fi is used in run mode.
static const uint32_t TIME_SYNC_PERIOD_MS = 3600000UL;
static const uint32_t TIME_RETRY_MS = 600000UL;
static const uint32_t TIME_TIMEOUT_MS = 1800UL;
bool clockValid = false;
uint32_t nextTimeSyncAtMs = 0;
char clockText[6] = "--:--";
int32_t clockMinuteStamp = -1;

// OLED-only overspeed timer: starts above 90 km/h, resets at <= 90 km/h.
// Uses real elapsed milliseconds rather than counting F902 responses.
// No extra tachograph queries, LEDs, buzzer, Wi-Fi or BLE changes.
static const uint16_t OVERSPEED_LIMIT_RAW = 90U * 256U;
bool overspeedActive = false;
uint32_t overspeedStartedAtMs = 0;
uint32_t overspeedLastShownSec = 0xFFFFFFFFUL;


// ============================================================
// BLE RX FIFO
// ============================================================

portMUX_TYPE rxMux =
  portMUX_INITIALIZER_UNLOCKED;

// Credits granted at startup must match available RX packet slots.
// Preserve 23.11's proven initial grant of 32, with 32 real slots.
static const uint8_t RX_CAPACITY = 32;
static const size_t RX_PACKET_MAX = 128;
struct RxPacket { uint8_t data[RX_PACKET_MAX]; uint8_t size; };
RxPacket rxQueue[RX_CAPACITY];
volatile uint8_t rxHead = 0, rxTail = 0, rxCount = 0;
volatile bool rxQueueOverflow = false;

// Credit returned only AFTER dequeue + parser handling, never in callback.
volatile uint8_t creditsToReturn = 0;


// ============================================================
// CREDIT CALLBACK
// ============================================================

portMUX_TYPE creditMux =
  portMUX_INITIALIZER_UNLOCKED;

// Tachograph grants are additive. One indication holds 0..254;
// 0xFF is a protocol-level close/reject, NOT +255 credits.
volatile uint32_t creditReceivedPending = 0;
volatile bool creditCounterOverflow = false;
volatile bool creditRejected = false;
volatile bool creditMalformed = false;
uint32_t diagCreditGranted = 0, diagCreditUsed = 0;


// ============================================================
// BLE FLAGS
// ============================================================

volatile bool disconnected = false;

volatile bool passkeyShown = false;
volatile uint32_t pairingPasskey = 0;

volatile bool passkeyEntryRequested = false;
static uint16_t pairingConn = UINT16_MAX;
static portMUX_TYPE pairingMux=portMUX_INITIALIZER_UNLOCKED;
static bool sessionSecurityFault=false;
static const uint32_t SECURITY_WAIT_MS=30000UL;

// Instrumentacja RX: tylko liczniki i OLED przy bledzie.
// Bez zmian w ramkach, subskrypcjach i sekwencji F912.
volatile uint32_t traceFifoCb = 0;
volatile uint32_t traceCreditCb = 0;
uint32_t traceParseCount = 0;
uint32_t traceBadChecksum = 0;
uint32_t traceF912TxOk = 0;
uint32_t traceStartTxOk = 0;
bool traceSecureOk = false;



// ============================================================
// BUTTON DEBOUNCE
// ============================================================

const uint32_t DEBOUNCE_MS = 40;

bool lastConfirm = HIGH;
bool lastBack = HIGH;
bool lastEncoderPush = HIGH;

uint32_t confirmChangeMs = 0;
uint32_t backChangeMs = 0;
uint32_t encoderPushChangeMs = 0;


// ============================================================
// POMOCNICZE - OLED
// ============================================================

void drawHeader(const char* txt)
{
  oled.clearBuffer();

  oled.setFont(u8g2_font_6x10_tf);

  oled.setCursor(0, 10);
  oled.print(txt);

  oled.drawHLine(0, 13, 128);
}


void showMessage(
  const char* title,
  const String& line1 = "",
  const String& line2 = "",
  const String& line3 = "",
  const String& line4 = ""
)
{
  drawHeader(title);

  if (line1.length())
  {
    oled.setCursor(0, 25);
    oled.print(line1);
  }

  if (line2.length())
  {
    oled.setCursor(0, 36);
    oled.print(line2);
  }

  if (line3.length())
  {
    oled.setCursor(0, 47);
    oled.print(line3);
  }

  if (line4.length())
  {
    oled.setCursor(0, 60);
    oled.print(line4);
  }

  oled.sendBuffer();
}


#include "TrackBoxDiagRuntime.h"

// 2.5.1 native GATT callback, no NimBLETaskData wait in loop().
static tbgatt::Guard gattGuard;
static portMUX_TYPE gattMux=portMUX_INITIALIZER_UNLOCKED;
void stopDiagnosticPolling(const char* reason);
static bool gattBusy() {
  portENTER_CRITICAL(&gattMux); bool busy=gattGuard.busy(); portEXIT_CRITICAL(&gattMux);
  return busy;
}
static int gattWriteCB(uint16_t conn, const struct ble_gatt_error* error,
                      struct ble_gatt_attr* attr, void* arg) {
  (void)attr;
  const uint32_t ticket=(uint32_t)(uintptr_t)arg;
  portENTER_CRITICAL(&gattMux);
  gattGuard.finish(ticket,conn,error?error->status:-1);
  portEXIT_CRITICAL(&gattMux);
  return 0; // callback records only; no GATT calls, display, logging, or flash here
}
static uint16_t linkSecurityFlags() {
  if(!client || !client->isConnected() || bleGapDisconnectSeen)return 0;
  const NimBLEConnInfo info=client->getConnInfo();
  if(info.getConnHandle()!=client->getConnHandle())return 0;
  return (info.isEncrypted()?1:0)|(info.isAuthenticated()?2:0)|
         (info.isBonded()?4:0)|(uint16_t(info.getSecKeySize())<<8);
}
static bool linkSecurityOk() {
  const uint16_t f=linkSecurityFlags();
  return tbodo::securityOk(f&1,f&2,f&4,uint8_t(f>>8));
}
static bool submitGatt(tbgatt::Kind kind, NimBLERemoteCharacteristic* ch,
                       const uint8_t* data, uint16_t len, uint16_t code) {
  if(gattTransportFailed||bleGapDisconnectSeen||!client||!client->isConnected()||!ch||!data||!len)return false;
  if(!linkSecurityOk()) {
    sessionSecurityFault=true;
    gattTransportFailed=true;
    diagLog(EV_SECURE_RESULT,0,linkSecurityFlags());
    return false;
  }
  const uint16_t conn=client->getConnHandle();
  portENTER_CRITICAL(&gattMux); uint32_t ticket=gattGuard.begin(kind,conn,code,millis()); portEXIT_CRITICAL(&gattMux);
  if(!ticket)return false;
  // ble_gattc_write_flat copies the payload before returning.
  int rc=ble_gattc_write_flat(conn,ch->getHandle(),data,len,gattWriteCB,(void*)(uintptr_t)ticket);
  if(rc!=0) {portENTER_CRITICAL(&gattMux);gattGuard.finish(ticket,conn,rc);portEXIT_CRITICAL(&gattMux);}
  // Both an accepted request and immediate submit error are resolved by serviceGattWrite.
  return true;
}
static void markGattFault(const char* reason) {
  gattTransportFailed=true;
  itsCloseResult=ITS_CLOSE_FAILED;
  if(!diagnosticsPaused)stopDiagnosticPolling(reason);
  else {diagReason(reason);diagLog(EV_FAULT);}
}
static void serviceGattWrite() {
  tbgatt::Outcome out{};
  portENTER_CRITICAL(&gattMux); auto wait=gattGuard.poll(millis(),out); portEXIT_CRITICAL(&gattMux);
  if(wait==tbgatt::Wait::Soft) {
    diagLog(EV_TIMEOUT,0xA005);markGattFault("GATT WAIT >5S");
    showMessage("GATT WAIT","STOP zapytan","Czekam na stos","Bez auto-retry");
  } else if(wait==tbgatt::Wait::Hard) {
    diagLog(EV_TIMEOUT,0xA035);markGattFault("GATT WAIT >35S");
    bleClosePending=false;bleCloseUnconfirmed=true;diagFinish(false);
    showMessage("GATT STOP","Brak wyniku GATT","CONF=LOG","Nie resetuj tacho");
  } else if(wait==tbgatt::Wait::Done) {
    bool ok=out.status==0||out.status==BLE_HS_EDONE;
    uint8_t ev=out.kind==tbgatt::FIFO?EV_TX_RESULT:out.kind==tbgatt::CREDIT?EV_CREDIT_RESULT:EV_CLOSE_WRITE;
    // aux is the actual NimBLE status (0 = success), not a boolean.
    diagLog(ev,out.code,(uint16_t)out.status);
    Serial.printf("GATT result kind=%u code=%04X rc=%d time=%lu ms late=%d\n",
      (unsigned)out.kind,out.code,out.status,(unsigned long)out.elapsed,out.late);
    if(!ok||out.late) {
      // NimBLE 2.5.1 calls the write timeout callback and then itself invokes
      // ble_gap_terminate. Do not race that termination with our own command.
      if(out.status==BLE_HS_ETIMEOUT || out.status==BLE_HS_ENOTCONN) {
        gattAwaitStackGap=true;gattStackGapAt=millis();
      }
      markGattFault(out.kind==tbgatt::FIFO?"FIFO GATT FAIL":out.kind==tbgatt::CREDIT?"CREDIT GATT FAIL":"CLOSE GATT FAIL");
      return;
    }
    if(out.kind==tbgatt::FIFO) {
      --tachoCredits; ++diagCreditUsed;
      if(out.code==0xF902)++traceF902TxOk;
      else if(out.code==0xF912)++traceF912TxOk;
      else if(out.code==0x81)++traceStartTxOk;
      else if(out.code==0xF99A)++dailyDriveTxCount;
      requestStartMs=millis(); // application response timer begins only after ATT completion
    } else if(out.kind==tbgatt::CLOSE && !gattTransportFailed)itsCloseResult=ITS_CLOSE_ATT_OK;
  }
}
static void abandonGattOnGap() {
  portENTER_CRITICAL(&gattMux);bool pending=gattGuard.busy();gattGuard.abandon();portEXIT_CRITICAL(&gattMux);
  if(pending) {gattTransportFailed=true;itsCloseResult=ITS_CLOSE_FAILED;diagLog(EV_TIMEOUT,0xA016);}
}


void showDiagReady()
{
  showMessage("F912 15 MIN", "BLE / ITS OK", "StartCommunication");
}

void showOdometerOnly()
{
  if (diagnosticsPaused) return;
  const uint32_t left = odoSchedule.secondsLeft(millis());
  drawHeader("F912 15 MIN");
  oled.setCursor(0,25);
  oled.print(odoSchedule.waiting() ? "ODCZYT F912..." : "BLE / F912 OK");
  oled.setFont(u8g2_font_7x14B_tf);
  oled.setCursor(0,43);
  if (hasOdometer) { oled.print(odometerKm,1); oled.print(" km"); }
  else oled.print("--- km");
  oled.setFont(u8g2_font_6x10_tf);
  oled.setCursor(0,60);
  if (odoSchedule.waiting()) oled.print("Czekam na licznik");
  else if (left == 0 && tachoCredits <= 0) oled.print("Czekam na credit");
  else {
    char buf[24];
    snprintf(buf,sizeof(buf),"Nastepny: %02lu:%02lu",
             (unsigned long)(left/60), (unsigned long)(left%60));
    oled.print(buf);
  }
  oled.sendBuffer();
  odoLastShownSec=left;
}

// ============================================================
// TACHOGRAPH CLOCK: F90B is 8 bytes per EU 2016/799, Table 40.
// Fields: quarter-seconds, minutes, hours, month, quarter-days,
// years since 1985, local minute/hour offsets. Time is UTC.
// Convert UTC to Norway's local time using automatic CET/CEST.
// ============================================================

static bool isLeapYear(int year)
{
  return (year % 4 == 0) && ((year % 100 != 0) || (year % 400 == 0));
}

static uint8_t daysInMonth(int year, uint8_t month)
{
  static const uint8_t days[] =
    {31,28,31,30,31,30,31,31,30,31,30,31};
  if (month < 1 || month > 12) return 0;
  return (month == 2 && isLeapYear(year)) ? 29 : days[month - 1];
}

// UTC Gregorian date -> Unix days (independent of host TZ).
static int64_t unixDaysFromCivil(int y, unsigned m, unsigned d)
{
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static bool refreshClockText()
{
  if (!clockValid) return false;

  const time_t utcNow = time(nullptr);
  struct tm localNow;
  if (localtime_r(&utcNow, &localNow) == nullptr) return false;

  const int32_t minuteStamp =
    (int32_t)localNow.tm_year * 527040L +
    (int32_t)localNow.tm_yday * 1440L +
    localNow.tm_hour * 60 + localNow.tm_min;

  if (minuteStamp == clockMinuteStamp) return false;
  clockMinuteStamp = minuteStamp;
  snprintf(clockText, sizeof(clockText), "%02d:%02d",
           localNow.tm_hour, localNow.tm_min);
  return true;
}

static void timeSyncFailed(const char* reason, bool unsupported = false)
{
  Serial.printf("F90B sync skipped: %s\n", reason);
  state = ST_ODOMETER_OK;
  nextTimeSyncAtMs = millis() +
    (unsupported ? TIME_SYNC_PERIOD_MS : TIME_RETRY_MS);
  // Keep any previously synchronized clock running; never invent a time.
}

static void handleTimeDateF90B(const uint8_t* bytes)
{
  if (state != ST_WAIT_TIME) return;

  const unsigned sec = bytes[0] / 4U;
  const unsigned minute = bytes[1];
  const unsigned hour = bytes[2];
  const unsigned month = bytes[3];
  const unsigned day = bytes[4] / 4U;
  const int year = 1985 + bytes[5];

  if (year < 2020 || year > 2100 || sec >= 60 || minute >= 60 ||
      hour >= 24 || month < 1 || month > 12 || day < 1 ||
      day > daysInMonth(year, month))
  {
    timeSyncFailed("invalid TimeDate fields");
    return;
  }

  const int64_t epoch =
    unixDaysFromCivil(year, month, day) * 86400LL +
    hour * 3600LL + minute * 60LL + sec;
  struct timeval tv;
  tv.tv_sec = (time_t)epoch;
  tv.tv_usec = (suseconds_t)(bytes[0] % 4U) * 250000;

  if (settimeofday(&tv, nullptr) != 0)
  {
    timeSyncFailed("settimeofday failed");
    return;
  }

  clockValid = true;
  clockMinuteStamp = -1;
  nextTimeSyncAtMs = millis() + TIME_SYNC_PERIOD_MS;
  state = ST_ODOMETER_OK;
  Serial.printf("F90B UTC: %04d-%02u-%02u %02u:%02u:%02u\n",
                year, month, day, hour, minute, sec);
  showSpeedAndOdometer();
}

// Overspeed display: only a large elapsed-seconds counter on the SH1106.
// The digits are centered, and we redraw only when the second changes.
void showOverspeedSeconds()
{
  if (!overspeedActive)
    return;

  const uint32_t elapsedSeconds =
    (uint32_t)(millis() - overspeedStartedAtMs) / 1000UL;

  if (elapsedSeconds == overspeedLastShownSec)
    return;

  overspeedLastShownSec = elapsedSeconds;

  char digits[16];
  if (elapsedSeconds < 100UL)
    snprintf(digits, sizeof(digits), "%02lu", (unsigned long)elapsedSeconds);
  else
    snprintf(digits, sizeof(digits), "%lu", (unsigned long)elapsedSeconds);

  oled.clearBuffer();
  oled.setFont(u8g2_font_logisoso42_tn);
  if (oled.getStrWidth(digits) > 124)
    oled.setFont(u8g2_font_logisoso32_tn);
  if (oled.getStrWidth(digits) > 124)
    oled.setFont(u8g2_font_logisoso24_tn);

  const int16_t width = oled.getStrWidth(digits);
  const int16_t x = (128 - width) / 2;
  const int16_t y = (64 + oled.getAscent() + oled.getDescent()) / 2;
  oled.drawStr(x > 0 ? x : 0, y, digits);
  oled.sendBuffer();
}

// Large speed; odometer and HH:MM below. Diagnostic strings remain
// available on errors/Serial but are hidden in the driving view.
void showSpeedAndOdometer()
{
  // Preserve the diagnostic screen for 15s while BLE parsing continues.
  if (restProbeDisplayUntilMs != 0 &&
      (int32_t)(millis() - restProbeDisplayUntilMs) < 0)
    return;
  if (overspeedActive)
  {
    showOverspeedSeconds();
    return;
  }

  refreshClockText();
  oled.clearBuffer();

  char speedText[16];
  if (speedValid && (uint32_t)(millis() - speedLastOkMs) <= SPEED_STALE_MS)
    snprintf(speedText, sizeof(speedText), "%.1f", speedKmh);
  else
    snprintf(speedText, sizeof(speedText), "--.-");

  // Reserve the upper-right column for a large 7x14 local clock.
  // Use the measured clock width to keep 3-digit speed clear of the clock.
  oled.setFont(u8g2_font_7x14B_tf);
  const int16_t clockWidth = oled.getStrWidth(clockText);
  const int16_t clockX = 128 - clockWidth;
  const int16_t speedMaxWidth = clockX - 3;
  oled.drawStr(clockX, 14, clockText);

  oled.setFont(u8g2_font_logisoso32_tn);
  if (oled.getStrWidth(speedText) > speedMaxWidth)
    oled.setFont(u8g2_font_logisoso24_tn);
  if (oled.getStrWidth(speedText) > speedMaxWidth)
    oled.setFont(u8g2_font_7x14B_tf);
  oled.drawStr(0, 34, speedText);

  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(99, 34, "km/h");
  oled.drawHLine(0, 37, 128);

  // Existing F912 conversion and precision, no units or value changes.
  oled.setCursor(0, 48);
  if (hasOdometer)
    oled.print(odometerKm, 1);
  else
    oled.print("------.-");
  oled.print(" km");

  // START left; J daily driving time in a larger bold 7x14 right-hand area.
  // 7x14 baseline y=60 leaves room for font descenders; ODO ends at y=48.
  oled.setFont(u8g2_font_5x7_tf);
  oled.setCursor(0, 61);
  oled.print("Start:");
  oled.print(restStartValid ? restStartLocalText : "--:--");

  char driveText[16];
  if (dailyDriveValid)
    snprintf(driveText, sizeof(driveText), "J:%02u:%02u",
             (unsigned)(dailyDriveMinutes / 60U),
             (unsigned)(dailyDriveMinutes % 60U));
  else
    snprintf(driveText, sizeof(driveText), "J:--:--");
  oled.setFont(u8g2_font_7x14B_tf);
  const int16_t driveWidth = oled.getStrWidth(driveText);
  oled.drawStr(128 - driveWidth, 60, driveText);

  oled.sendBuffer();
}


// ITS Credits 0xFF once, including ambiguous initial credit-write failure.
// ATT Write Response is NOT confirmation of remote ITS application teardown.
void closeItsSession()
{
  transportConfigured=false;
  if(itsPeerClosed){itsCloseResult=ITS_CLOSE_PEER;return;}
  if(!itsOpenAttempted||itsCloseResult!=ITS_CLOSE_NONE)return;
  itsCloseResult=ITS_CLOSE_FAILED; // no confirmed close until actual ATT callback
  if(gattTransportFailed||bleGapDisconnectSeen||!client||!client->isConnected()||!diagCredits)return;
  const uint8_t closeCommand=0xFF;
  diagLog(EV_CLOSE_WRITE,0xFF,0xFFFF);
  if(!submitGatt(tbgatt::CLOSE,diagCredits,&closeCommand,1,0xFF))gattTransportFailed=true;
}

void beginControlledBleClose(const char* reason)
{
  odoSchedule.stop();
  startup.stop();
  if (bleClosePending || bleCloseUnconfirmed) return;
  diagReason(reason);
  diagLog(EV_CLOSE_BEGIN);
  diagnosticsPaused = true;
  speedPollingEnabled = false;
  speedValid = false;
  overspeedActive = false;
  f902GraceUntilMs = 0;
  f902HealthProbePending = false;
  speedRetryPending = false;
  retryOdometerPending = false;
  manualOdoPending = false;
  periodicOdoInFlight = false;
  restProbePending = false;
  state = ST_ERROR;
  expectedDisconnect = true;
  bleClosePending = true;
  Serial.printf("BLE CLOSE BEGIN: %s\n", reason);
  // Do not issue another write while an ATT operation is outstanding.
  bleCloseStartedMs=millis();
  bleCloseWriteStarted=false;bleGapScheduled=false;
  bleGapCommandAt=0;
  bleGapCommandPending=false;
}
void serviceControlledBleClose()
{
  if (!bleClosePending || bleGapDisconnectSeen || gattBusy()) return;
  uint32_t now = millis();
  if(gattAwaitStackGap) {
    if((uint32_t)(now-gattStackGapAt)>=BLE_CLOSE_CONFIRM_TIMEOUT_MS) {
      bleClosePending=false;bleCloseUnconfirmed=true;
      diagLog(EV_TIMEOUT,0xA016);diagFinish(false);
      showMessage("GATT STOP","Brak GAP ze stosu","CONF=LOG","Retry zablokowany");
    }
    return; // stack already terminating, or no connection; do not send FF or GAP command
  }
  if(!bleCloseWriteStarted) {
    bleCloseWriteStarted=true;
    closeItsSession();
    return;
  }
  // After ATT completion, give the remote application time to settle.
  if(!bleGapScheduled) {
    bleGapScheduled=true;bleGapCommandAt=now+ITS_CLOSE_SETTLE_MS;
    bleGapCommandPending=true;
    return;
  }
  if (bleGapCommandPending && (int32_t)(now - bleGapCommandAt) >= 0)
  {
    bleGapCommandPending = false;
    bleCloseStartedMs = now;
    if (client != nullptr && client->isConnected())
    {
      diagLog(EV_GAP_CMD,0,0xFFFF);
      bool issued = client->disconnect();
      diagLog(EV_GAP_CMD,0,issued?1:0);
      Serial.printf("BLE disconnect issued=%d (not a confirmation)\n", (int)issued);
    }
    // If isConnected()==false still await the actual GAP callback.
  }
  if (!bleGapCommandPending && (uint32_t)(now - bleCloseStartedMs) >= BLE_CLOSE_CONFIRM_TIMEOUT_MS &&
      !bleGapDisconnectSeen)
  {
    bleClosePending = false;
    bleCloseUnconfirmed = true;
    diagLog(EV_TIMEOUT,0x0001);
    diagFinish(false);
    Serial.println("BLE GAP timeout: retry locked");
    showMessage("BLE STOP", "Brak onDisconnect", "Retry ZABLOKOWANY",
                "Nie resetuj tacho");
  }
}

void showF902Trace()
{
  // Four concise lines fit SH1106 128x64 and can be photographed.
  showMessage("F902 TIMEOUT",
              String("TX:") + traceF902TxOk + " OK:" + traceF902RxOk,
              String("CS:") + traceF902ChecksumBad + " LATE:" + traceF902Late,
              String("BAD:") + traceF902Unexpected +
                " AGE:" + (f902TimeoutLastValidAgeMs / 1000UL) + "s",
              "STOP / BACK");
}

void stopDiagnosticPolling(const char* reason)
{
  odoSchedule.stop();
  startup.stop();
  if (diagnosticsPaused) return;
  diagReason(reason);
  diagLog(EV_FAULT);
  diagnosticsPaused = true;
  speedPollingEnabled = false;
  speedRetryPending = false;
  retryOdometerPending = false;
  periodicOdoInFlight = false;
  manualOdoPending = false;
  overspeedActive = false;
  speedValid = false;
  state = ST_ERROR;
  uint32_t fifoFrames=0, creditEvents=0;
  portENTER_CRITICAL(&rxMux);
  fifoFrames = traceFifoCb;
  portEXIT_CRITICAL(&rxMux);
  portENTER_CRITICAL(&creditMux);
  creditEvents = traceCreditCb;
  portEXIT_CRITICAL(&creditMux);
  Serial.printf("RXPROTECT STOP %s fifo=%lu parsed=%lu credits=%lu F912=%lu\\n",
      reason, (unsigned long)fifoFrames,
      (unsigned long)traceParseCount, (unsigned long)creditEvents,
      (unsigned long)traceF912TxOk);
  // Transport fault: close ITS then GAP in the controlled state machine.
  beginControlledBleClose(reason);
  showMessage("TrackBox RX SAFE", String(reason),
              String("FIFO:")+fifoFrames+" PAR:"+traceParseCount,
              String("CR:")+creditEvents+" TX:"+traceF912TxOk,
              "STOP / BACK");
}

// Optional F99A failures must never take down working F902/F912 reads.
void dailyDriveUnavailable(const char* reason)
{
  Serial.printf("Optional F99A disabled for session: %s\\n", reason);
  dailyDriveEnabled = false;
  dailyDriveValid = false;
  // Re-establish idle state without sending an automatic retry.
  state = ST_ODOMETER_OK;
  // Wait before regular F902 to let any late F99A data arrive and be ignored.
  nextSpeedRequestAt = millis() + 3000UL;
  if (!overspeedActive) showSpeedAndOdometer();
}

// F997 is a read-only, optional DID. Show its data separately from START.
// The normal driving dashboard is never populated with this timestamp.
void finishRestProbe(const char* header, const String& line1,
                     const String& line2, const String& line3,
                     const String& line4)
{
  state = ST_ODOMETER_OK;
  if (restManualInFlight)
  {
    restProbeDisplayUntilMs = millis() + 15000UL;
    showMessage(header, line1, line2, line3, line4);
  }
  else if (!diagnosticsPaused)
  {
    // Automatic read is silent; only dashboard START is updated.
    showSpeedAndOdometer();
  }
}

void restProbeReply(const uint8_t* bytes)
{
  if (state != ST_WAIT_REST)
  {
    Serial.println("Late F997 ignored");
    return;
  }
  Serial.print("F997 raw:");
  for (unsigned i = 0; i < 8; ++i)
    Serial.printf(" %02X", bytes[i]);
  Serial.println();

  // ISO 16844-7: 8-byte SAE J1939 TimeDate structure, UTC.
  const unsigned sec = bytes[0] / 4U;
  const unsigned minute = bytes[1];
  const unsigned hour = bytes[2];
  const unsigned month = bytes[3];
  const unsigned day = bytes[4] / 4U;
  const int year = 1985 + bytes[5];
  if (year < 2020 || year > 2100 || sec >= 60 || minute >= 60 ||
      hour >= 24 || month < 1 || month > 12 || day < 1 ||
      day > daysInMonth(year, month))
  {
    char h1[32], h2[32];
    snprintf(h1, sizeof(h1), "%02X %02X %02X %02X",
             bytes[0], bytes[1], bytes[2], bytes[3]);
    snprintf(h2, sizeof(h2), "%02X %02X %02X %02X",
             bytes[4], bytes[5], bytes[6], bytes[7]);
    finishRestProbe("F997 RAW / ERROR", h1, h2,
                    "Nieznany czas", "START bez zmian");
    return;
  }
  const time_t utcEpoch = (time_t)(
      unixDaysFromCivil(year, month, day) * 86400LL +
      hour * 3600LL + minute * 60LL + sec);
  struct tm localRest;
  if (localtime_r(&utcEpoch, &localRest) == nullptr)
  {
    finishRestProbe("F997 CONVERT ERR", "Brak konwersji",
                    "UTC->czas Norwegii", "START bez zmian", "");
    return;
  }
  char utcText[32], localText[32];
  snprintf(utcText, sizeof(utcText), "UTC %02u.%02u %02u:%02u",
           day, month, hour, minute);
  snprintf(localText, sizeof(localText), "NO  %02d.%02d %02d:%02d",
           localRest.tm_mday, localRest.tm_mon+1,
           localRest.tm_hour, localRest.tm_min);
  Serial.printf("F997 LAST REST END UTC %04d-%02u-%02u %02u:%02u:%02u; Norway %04d-%02d-%02d %02d:%02d\\n",
      year, month, day, hour, minute, sec,
      localRest.tm_year+1900, localRest.tm_mon+1, localRest.tm_mday,
      localRest.tm_hour, localRest.tm_min);

  // A real F90B UTC clock is mandatory. Never reuse yesterday's last rest.
  // Keep the timestamp within a plausible current shift (up to 18h old).
  const int64_t ageSeconds = (int64_t)time(nullptr) - (int64_t)utcEpoch;
  if (clockValid && ageSeconds >= 0 &&
      ageSeconds <= REST_START_MAX_AGE_SEC)
  {
    snprintf(restStartLocalText, sizeof(restStartLocalText), "%02d:%02d",
             localRest.tm_hour, localRest.tm_min);
    restStartValid = true;
    Serial.printf("F997 START proxy accepted: %s age=%lld seconds\\n",
                  restStartLocalText, (long long)ageSeconds);
  }
  else
  {
    restStartValid = false;
    strcpy(restStartLocalText, "--:--");
    Serial.printf("F997 START proxy NOT fresh: clock=%d age=%lld seconds\\n",
                  (int)clockValid, (long long)ageSeconds);
  }

  finishRestProbe("F997 KONIEC REST", utcText, localText,
                  restStartValid ? "START~F997 OK" : "ZBYT STARE/BEZ CLK",
                  "PUSH=powtorz");
}

void dailyDriveReply(uint8_t hi, uint8_t lo)
{
  if (state != ST_WAIT_DAILY)
  {
    Serial.println("Late F99A ignored");
    return;
  }
  const uint16_t raw = ((uint16_t)hi << 8) | lo; // 1 minute / bit
  // 0xFB00..0xFFFF are special/invalid numerical indications.
  if (raw >= 0xFB00U)
  {
    dailyDriveUnavailable("F99A special value");
    return;
  }
  dailyDriveMinutes = raw;
  dailyDriveValid = true;
  dailyDriveRxCount++;
  state = ST_ODOMETER_OK;
  Serial.printf("F99A daily drive=%u min (%u:%02u) TX=%lu OK=%lu\\n",
                (unsigned)raw, (unsigned)(raw/60U), (unsigned)(raw%60U),
                (unsigned long)dailyDriveTxCount,
                (unsigned long)dailyDriveRxCount);
  showSpeedAndOdometer();
}

void onOdometerReadOk()
{
  if (!odoSchedule.accept(millis())) return;
  hasOdometer = true;
  periodicOdoInFlight = false;
  state = ST_ODOMETER_OK;
  Serial.printf("F912 OK: %.3f km; next in 900 s\n",odometerKm);
  showOdometerOnly();
}

void speedReadFailed(uint8_t nrc, bool timeout, bool invalid)
{
  speedValid = false;
  speedTimedOut = timeout;
  speedPayloadInvalid = invalid;
  speedLastNrc = nrc;
  speedStaleDrawn = false;
  if (timeout && state == ST_WAIT_SPEED && !diagnosticsPaused &&
      client != nullptr && client->isConnected() && transportConfigured)
  {
    // Keep ST_WAIT_SPEED so no other request overlaps; accept a matching late positive.
    if (f902GraceUntilMs == 0)
    {
      diagLog(EV_TIMEOUT,0xF902);
      f902TimeoutLastValidAgeMs = speedLastOkMs ? millis() - speedLastOkMs : 0;
      f902GraceUntilMs = millis() + F902_PASSIVE_GRACE_MS;
      overspeedActive = false;
      Serial.println("F902 timeout: grace for original response, no new FIFO request");
      showSpeedAndOdometer();
    }
    return;
  }
  stopDiagnosticPolling(timeout ? "F902 TX/TIMEOUT" :
                        invalid ? "F902 INVALID" : "F902 NRC");
}

void handleSpeedBytes(uint8_t msb, uint8_t lsb)
{
  if (state != ST_WAIT_SPEED)
  {
    traceF902Late++;
    Serial.printf("Late/unexpected F902 positive: state=%d count=%lu\\n",
                  (int)state, (unsigned long)traceF902Late);
    return;
  }

  const uint16_t raw = ((uint16_t)msb << 8) | lsb;
  if (raw > 0xFAFF) // ISO range 0...250.996 km/h
  {
    traceF902Unexpected++;
    Serial.printf("F902 invalid raw=%04X\n", raw);
    speedReadFailed(0, false, true);
    return;
  }

  if (f902GraceUntilMs != 0)
  {
    traceF902Late++;
    f902GraceUntilMs = 0;
    Serial.println("F902 late positive: original session resumed");
  }
  speedRetryAttempts = 0;
  speedRaw = raw;
  speedKmh = raw / 256.0f;
  speedLastOkMs = millis();
  traceF902RxOk++;
  traceF902LastRttMs = (uint32_t)(speedLastOkMs - requestStartMs);
  if (traceF902LastRttMs > traceF902MaxRttMs)
    traceF902MaxRttMs = traceF902LastRttMs;
  speedValid = true;

  // Only a valid, actual F902 speed measurement switches modes.
  // Exactly 90.0 km/h is NOT an overspeed.
  if (raw > OVERSPEED_LIMIT_RAW)
  {
    if (!overspeedActive)
    {
      overspeedActive = true;
      overspeedStartedAtMs = millis();
      overspeedLastShownSec = 0xFFFFFFFFUL;
      Serial.println("OVERSPEED >90: elapsed seconds display ON");
    }
  }
  else if (overspeedActive)
  {
    overspeedActive = false;
    overspeedLastShownSec = 0xFFFFFFFFUL;
    Serial.println("OVERSPEED <=90: standard screen restored");
  }
  speedRetryPending = false;
  speedTimedOut = false;
  speedStaleDrawn = false;
  speedReplies++;
  state = ST_ODOMETER_OK;
  nextSpeedRequestAt = millis() + SPEED_POLL_MS;
  Serial.printf("F902 speed=%.3f km/h raw=%04X\n", speedKmh, raw);
  showSpeedAndOdometer();
}


// ============================================================
// HEX DUMP
// ============================================================

void printHex(
  const char* prefix,
  const uint8_t* data,
  size_t length
)
{
  Serial.print(prefix);

  for (size_t i = 0; i < length; i++)
  {
    if (data[i] < 0x10)
      Serial.print("0");

    Serial.print(data[i], HEX);

    if (i + 1 < length)
      Serial.print(" ");
  }

  Serial.println();
}


// ============================================================
// CHECKSUM KWP2000
//
// ISO 14230:
// checksum = suma wszystkich poprzednich bajtow mod 256
// ============================================================

uint8_t kwpChecksum(
  const uint8_t* data,
  size_t length
)
{
  uint16_t sum = 0;

  for (size_t i = 0; i < length; i++)
    sum += data[i];

  return (uint8_t)(sum & 0xFF);
}


bool checkKwpChecksum(
  const uint8_t* data,
  size_t length
)
{
  if (length < 2)
    return false;

  uint8_t expected =
    kwpChecksum(data, length - 1);

  return expected == data[length - 1];
}


// ============================================================
// CREDIT -> TACHO
// ============================================================

bool giveCreditsToTacho(uint8_t count)
{
  if (diagCredits == nullptr || diagnosticsPaused || bleGapDisconnectSeen ||
      client == nullptr || !client->isConnected()) return false;

  Serial.print("TX Credits -> Tacho: ");
  Serial.println(count);

  diagLog(EV_CREDIT_TX,count);
  return submitGatt(tbgatt::CREDIT,diagCredits,&count,1,count);
}


// ============================================================
// TX FIFO
// ============================================================

bool sendDiagPacket(
  const uint8_t* data,
  size_t length
)
{
  if (diagnosticsPaused || !transportConfigured || bleGapDisconnectSeen ||
      client == nullptr || !client->isConnected())
  {
    Serial.println("TX ERROR: BLE/ITS unavailable or paused");
    return false;
  }

  if (diagFifo == nullptr)
  {
    Serial.println("TX ERROR: FIFO null");
    return false;
  }

  if (tachoCredits <= 0)
  {
    Serial.println("TX ERROR: no tacho credits");

    showMessage(
      "TrackBox G2",
      "Brak credit",
      "od tachografu"
    );

    return false;
  }

  // Smart Tachograph V2 ITS Transport Protocol, sec. 4.6.4:
  // First BLE packet: [totalPackets=1][packetNumber=1][diagnostic data].
  // Both permitted requests (one startup and F912) fit one minimum-MTU packet.
  // Min ATT_MTU=23, ATT overhead=3 => 20 value bytes;
  // the 2 packet-info bytes leave up to 18 diagnostic bytes.
  const bool permittedStart = state==ST_WAIT_STARTCOMM && startup.waiting() &&
                              tbodo::allowedStartRequest(data,length);
  const bool permittedOdo = state==ST_WAIT_ODOMETER && startup.ready(millis()) &&
                            odoSchedule.waiting() && tbodo::allowedRequest(data,length);
  if (!permittedStart && !permittedOdo)
  {
    Serial.println("TX BLOCKED: only one startup or scheduled F912");
    return false;
  }

  uint8_t framed[20] = {0};
  framed[0] = 0x01;
  framed[1] = 0x01;
  memcpy(&framed[2], data, length);
  const size_t framedLength = length + 2;

  printHex("TX APP: ", data, length);
  printHex("TX FIFO: ", framed, framedLength);

  const uint16_t reqCode=diagFrameCode(data,length,true);
  diagLog(EV_TX_BEGIN,reqCode);
  return submitGatt(tbgatt::FIFO,diagFifo,framed,(uint16_t)framedLength,reqCode);
}


// ============================================================
// RDBI F912
//
// Oficjalna ramka Appendix 8:
//
// 80 EE F0 03 22 F9 12 CS
//
// Dla F0 checksum wychodzi 8E.
// Liczymy go programowo.
// ============================================================

bool sendInitialCommunication()
{
  if(diagnosticsPaused || gattBusy() || state!=ST_DIAG_READY ||
     !startup.begin())return false;
  state=ST_WAIT_STARTCOMM;
  requestStartMs=millis();
  if(!sendDiagPacket(tbodo::START_REQUEST,sizeof(tbodo::START_REQUEST)))return false;
  showMessage("F912 15 MIN","START COMM...","Czekam na C1","Bez auto-retry");
  return true;
}

bool sendOdometerRequest()
{
  // Startup must be confirmed; no other DID, manual read, or retry.
  if (diagnosticsPaused || gattBusy() ||
      (state!=ST_DIAG_READY && state!=ST_ODOMETER_OK) ||
      !startup.ready(millis()) || !odoSchedule.begin(millis())) return false;
  periodicOdoInFlight = hasOdometer;
  firstReadSent = true;
  state = ST_WAIT_ODOMETER;
  if (!sendDiagPacket(tbodo::REQUEST,sizeof(tbodo::REQUEST))) return false;
  requestStartMs = millis(); // serviceGattWrite restarts timer on ATT ACK.
  showOdometerOnly();
  return true;
}

// ============================================================
// BLE FIFO CALLBACK
// ============================================================

void fifoCallback(NimBLERemoteCharacteristic* chr,
                  uint8_t* data, size_t length, bool isNotify)
{
  if (!data || !length) return;
  portENTER_CRITICAL(&rxMux);
  traceFifoCb++;
  if (length > RX_PACKET_MAX || rxCount >= RX_CAPACITY)
    rxQueueOverflow = true;
  else
  {
    RxPacket& packet = rxQueue[rxHead];
    memcpy(packet.data, data, length);
    packet.size = (uint8_t)length;
    rxHead = (uint8_t)((rxHead + 1) % RX_CAPACITY);
    rxCount++;
  }
  portEXIT_CRITICAL(&rxMux);
}

// ============================================================
// BLE CREDIT CALLBACK
// ============================================================

void creditCallback(NimBLERemoteCharacteristic* chr,
                    uint8_t* data, size_t length, bool isNotify)
{
  portENTER_CRITICAL(&creditMux);
  traceCreditCb++;
  if(!data||length!=1||isNotify) {creditMalformed=true;portEXIT_CRITICAL(&creditMux);return;}
  if (data[0] == 0xFF)
    creditRejected = true;
  else if (creditReceivedPending > (2147483647UL - (uint32_t)data[0]))
    creditCounterOverflow = true;
  else
    creditReceivedPending += data[0];
  portEXIT_CRITICAL(&creditMux);
}

// ============================================================
// CLIENT CALLBACKS
// ============================================================

class TachoClientCallbacks
  : public NimBLEClientCallbacks
{
  void onConnect(
    NimBLEClient* pClient
  ) override
  {
    bleWasConnected = true;
    bleGapDisconnectSeen = false;
    bleLastGapReason = -1;
    Serial.println(
      "*** BLE CONNECTED ***"
    );
  }


  void onDisconnect(
    NimBLEClient* pClient,
    int reason
  ) override
  {
    Serial.printf(
      "*** BLE DISCONNECTED reason=%d ***\n",
      reason
    );

    bleLastGapDisconnectMs = millis();
    bleLastGapReason = reason;
    bleGapDisconnectSeen = true;
    disconnected = true;
  }


  void onConfirmPasskey(NimBLEConnInfo& connInfo, uint32_t pin) override
  {
    // The main task displays the number; only a fresh physical CONF can
    // accept it after the operator compares both screens.
    portENTER_CRITICAL(&pairingMux);
    pairingPasskey=pin;
    pairingConn=connInfo.getConnHandle();
    passkeyShown=true;
    portEXIT_CRITICAL(&pairingMux);
  }

  void onPassKeyEntry(NimBLEConnInfo& connInfo) override
  {
    (void)connInfo;
    portENTER_CRITICAL(&pairingMux);
    passkeyEntryRequested=true;
    portEXIT_CRITICAL(&pairingMux);
  }

  uint32_t onPassKeyDisplay(NimBLEConnInfo& connInfo) override
  {
    (void)connInfo;
    // Legacy display/input pairing is not supported by this prototype.
    // The main task aborts; no data is sent using this path.
    portENTER_CRITICAL(&pairingMux);
    passkeyEntryRequested=true;
    portEXIT_CRITICAL(&pairingMux);
    return esp_random() % 1000000UL; // undisplayed, unsupported challenge
  }

  void onAuthenticationComplete(
    NimBLEConnInfo& connInfo
  ) override
  {
    Serial.println();
    Serial.println(
      "*** AUTH COMPLETE ***"
    );

    Serial.print("Encrypted: ");

    Serial.println(
      connInfo.isEncrypted()
      ? "YES"
      : "NO"
    );
  }
};


TachoClientCallbacks clientCallbacks;


// ============================================================
// SCAN SE5000
// ============================================================

bool findTachograph()
{
  state = ST_SCAN;
  scanNotFound = false;
  lastScanDevices = 0;
  lastScanElapsedMs = 0;
  lastScanRounds = 0;
  tachoName = "";
  tachoAddress = "";

  NimBLEScan* scan = NimBLEDevice::getScan();
  if (!scan)
  {
    Serial.println("BLE scan NULL");
    scanNotFound = true;
    return false;
  }

  scan->stop();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(90);
  scan->setMaxResults(80);
  scan->setDuplicateFilter(0);

  const NimBLEUUID downloadUuid(UUID_DOWNLOAD_SERVICE);
  const NimBLEUUID diagUuid(UUID_DIAG_SERVICE);

  for (uint8_t round = 1; round <= 3; ++round)
  {
    lastScanRounds = round;
    showMessage(
      "TrackBox BLE SCAN",
      String("Proba ") + round + "/3",
      "Szukam SE5000...",
      "Pairing w tacho"
    );

    scan->stop();
    scan->clearResults();
    uint32_t started = millis();
    NimBLEScanResults found = scan->getResults(8000, false);
    uint32_t elapsed = (uint32_t)(millis() - started);
    lastScanElapsedMs += elapsed;
    lastScanDevices += found.getCount();
    Serial.printf("SCAN %u/3: %d devices, %lu ms\n",
                  round, found.getCount(), (unsigned long)elapsed);

    String uuidAddr = "";
    String uuidName = "";
    uint8_t uuidType = 0;
    int uuidRssi = -128;
    for (int k = 0; k < found.getCount(); ++k)
    {
      const NimBLEAdvertisedDevice* d = found.getDevice(k);
      if (!d) continue;
      String name = d->haveName() ? String(d->getName().c_str()) : String("");
      String upper = name;
      upper.toUpperCase();
      bool byName = upper.indexOf("SE5000") >= 0;
      bool byService = d->isAdvertisingService(downloadUuid) ||
                       d->isAdvertisingService(diagUuid);
      Serial.printf("BLE %d name='%s' addr=%s RSSI=%d service=%d\n",
                    k, name.c_str(), d->getAddress().toString().c_str(),
                    d->getRSSI(), byService);

      if (byName && d->isConnectable())
      {
        tachoName = name;
        tachoAddress = String(d->getAddress().toString().c_str());
        tachoAddressType = d->getAddressType();
        Serial.printf("SE5000 FOUND by NAME: %s\n", tachoAddress.c_str());
        return true;
      }
      if (byService && d->isConnectable() && d->getRSSI() > uuidRssi)
      {
        uuidAddr = String(d->getAddress().toString().c_str());
        uuidName = name.length() ? name : "SE5000 UUID";
        uuidType = d->getAddressType();
        uuidRssi = d->getRSSI();
      }
    }
    if (uuidAddr.length())
    {
      tachoName = uuidName;
      tachoAddress = uuidAddr;
      tachoAddressType = uuidType;
      Serial.printf("SE5000 FOUND by UUID: %s\n", tachoAddress.c_str());
      return true;
    }

    showMessage(
      "TrackBox BLE SCAN",
      String("Proba ") + round + "/3 BRAK",
      String("BLE: ") + found.getCount(),
      String("Czas: ") + elapsed + "ms",
      "Ponawiam..."
    );
    delay(400);
  }
  scanNotFound = true;
  Serial.printf("SE5000 NOT FOUND: scans=%u devices=%lu elapsed=%lu ms\n",
                lastScanRounds, (unsigned long)lastScanDevices,
                (unsigned long)lastScanElapsedMs);
  return false;
}

// ============================================================
// CONNECT
// ============================================================

// Bounded authentication wait, only during explicit BACK startup. No
// secureConnection retry path; no blind confirmation or bond clearing.
bool pressed(uint8_t pin, bool& lastState, uint32_t& changeMs);
static bool secureLinkOnce()
{
  portENTER_CRITICAL(&pairingMux);
  passkeyShown=false;passkeyEntryRequested=false;pairingConn=UINT16_MAX;
  portEXIT_CRITICAL(&pairingMux);
  const uint16_t handle=client->getConnHandle();
  if(linkSecurityOk())return true;
  int rc=0;
  if(!NimBLEDevice::startSecurity(handle,&rc)) {
    Serial.printf("SEC start rc=%d\n",rc);
    return false;
  }
  const uint32_t started=millis();
  bool asking=false,challengeSeen=false;
  lastBack=digitalRead(PIN_BACK);
  backChangeMs=millis();
  lastConfirm=digitalRead(PIN_CONFIRM);
  confirmChangeMs=millis();
  while(client->isConnected() && !bleGapDisconnectSeen &&
        uint32_t(millis()-started)<SECURITY_WAIT_MS) {
    bool offered=false, unsupported=false;
    uint32_t number=0;uint16_t offeredHandle=UINT16_MAX;
    portENTER_CRITICAL(&pairingMux);
    offered=passkeyShown;passkeyShown=false;
    unsupported=passkeyEntryRequested;
    number=pairingPasskey;offeredHandle=pairingConn;
    portEXIT_CRITICAL(&pairingMux);
    if(unsupported || (offered && offeredHandle!=handle))return false;
    if(offered) {
      if(challengeSeen)return false; // do not confirm multiple challenges
      challengeSeen=true;
      char buf[12];
      snprintf(buf,sizeof(buf),"%06lu",(unsigned long)number);
      showMessage("POROWNAJ KOD",String(buf),"Taki sam w tacho?","CONF=TAK BACK=NIE");
      lastConfirm=digitalRead(PIN_CONFIRM);
      confirmChangeMs=millis();
      asking=true;
    }
    if(pressed(PIN_BACK,lastBack,backChangeMs))return false;
    if(asking && pressed(PIN_CONFIRM,lastConfirm,confirmChangeMs)) {
      NimBLEConnInfo info=client->getConnInfo();
      if(info.getConnHandle()!=handle || !client->isConnected() ||
         bleGapDisconnectSeen || !NimBLEDevice::injectConfirmPasskey(info,true))return false;
      asking=false;
      showMessage("BLE SECURITY","Czekam na tacho","Bez auto-retry");
    }
    if(!asking && linkSecurityOk())return true;
    delay(20); // bounded wait; all BLE callbacks run on the NimBLE task
  }
  return false;
}

bool connectTachograph()
{
  state = ST_CONNECT;

  showMessage(
    "TrackBox G2",
    "SE5000 znaleziony",
    "Laczenie...",
    tachoName
  );

  // Prior clients are released only by guarded restartConnection().
  if (client != nullptr)
  {
    Serial.println("CONNECT BLOCKED: previous client exists");
    return false;
  }

  client =
    NimBLEDevice::createClient();

  if (client == nullptr)
    return false;

  client->setClientCallbacks(
    &clientCallbacks,
    false
  );

  client->setConnectionParams(
    12,
    24,
    0,
    200
  );

  client->setConnectTimeout(10000);
  client->setConnectRetries(0); // disable NimBLE 0x3E connection retry

  NimBLEAddress address(
    tachoAddress.c_str(),
    tachoAddressType
  );

  Serial.println();
  Serial.println(
    "Connecting SE5000..."
  );

  diagLog(EV_CONNECT_BEGIN);
  const bool linkOk=client->connect(address);
  diagLog(EV_CONNECT_RESULT,linkOk?1:0);
  if (!linkOk)
  {
    Serial.println(
      "CONNECT FAILED"
    );

    return false;
  }

  Serial.println(
    "BLE CONNECT OK"
  );

  Serial.printf(
    "RSSI: %d dBm\n",
    client->getRssi()
  );

  // ========================================================
  // SECURITY / BONDING
  // ========================================================

  state = ST_SECURITY;

  showMessage(
    "TrackBox G2",
    "BLE polaczone",
    "Security..."
  );

  Serial.println(
    "Securing BLE..."
  );

  diagLog(EV_SECURE_BEGIN);
  const bool secure=secureLinkOnce();
  const uint16_t flags=linkSecurityFlags();
  diagLog(EV_SECURE_RESULT,secure?1:0,flags);
  Serial.printf("SEC flags=%04X (key size high byte, enc/auth/bond low bits)\n",flags);
  traceSecureOk=secure;sessionSecurityFault=!secure;

  Serial.print(
    "secureConnection: "
  );

  Serial.println(
    secure
    ? "OK"
    : "FAILED"
  );

  if (!secure)
  {
    Serial.println(
      "Security nie przeszlo."
    );

    return false;
  }

  Serial.print(
    "Bonded: "
  );

  Serial.println(
    NimBLEDevice::isBonded(
      client->getPeerAddress()
    )
    ? "YES"
    : "NO"
  );

  return true;
}


// ============================================================
// SETUP DIAGNOSTIC TRANSPORT
// ============================================================

bool setupDiagnosticTransport()
{
  state = ST_DIAG_SETUP;
  if(!linkSecurityOk()) {sessionSecurityFault=true;return false;}

  showMessage(
    "TrackBox G2 DIAG",
    "Szukam uslugi...",
    "Diagnostics"
  );

  Serial.println();
  Serial.println(
    "=== DIAGNOSTICS SERVICE ==="
  );

  diagService =    client->getService(
      UUID_DIAG_SERVICE
    );

  if (diagService == nullptr)
  {
    Serial.println(
      "DIAG SERVICE NOT FOUND"
    );

    return false;
  }

  Serial.println(
    "Diagnostics service OK"
  );


  diagFifo =
    diagService->getCharacteristic(
      UUID_DIAG_FIFO
    );

  diagCredits =
    diagService->getCharacteristic(
      UUID_DIAG_CREDITS
    );


  if (diagFifo == nullptr)
  {
    Serial.println(
      "DIAG FIFO NOT FOUND"
    );

    return false;
  }


  if (diagCredits == nullptr)
  {
    Serial.println(
      "DIAG CREDITS NOT FOUND"
    );

    return false;
  }


  Serial.println(
    "FIFO characteristic OK"
  );

  Serial.println(
    "Credits characteristic OK"
  );


  // ========================================================
  // Tachograf -> ESP przez INDICATION
  // false = indications, nie notifications
  // ========================================================

  if (!diagFifo->subscribe(
        false,
        fifoCallback,
        true))
  {
    Serial.println(
      "FIFO subscribe FAILED"
    );

    return false;
  }


  if (!diagCredits->subscribe(
        false,
        creditCallback,
        true))
  {
    Serial.println(
      "Credits subscribe FAILED"
    );

    return false;
  }


  Serial.println(
    "INDICATIONS enabled"
  );


  // ========================================================
  // MY DAJEMY TACHOGRAFOWI 32 CREDIT
  // ========================================================

  delay(100);

  if(!linkSecurityOk()) {sessionSecurityFault=true;return false;}
  itsOpenAttempted = true;
  if (!giveCreditsToTacho(32))
  {
    Serial.println(
      "Credit write FAILED"
    );

    return false;
  }


  transportConfigured = true;

  showMessage(
    "TrackBox G2 DIAG",
    "FIFO + Credits OK",
    "Czekam tacho..."
  );


  return true;
}


// ============================================================
// RX PARSER
// ============================================================

void handleKwpFrame(const uint8_t* data, size_t length)
{
  ++traceParseCount;
  if(diagnosticsPaused)return;
  if(state==ST_WAIT_STARTCOMM && startup.waiting()) {
    if(!tbodo::parseStart(data,length)) {
      stopDiagnosticPolling("START COMM BAD RX");
      return;
    }
    if(!startup.accept(millis())) {
      stopDiagnosticPolling("START COMM STATE");return;
    }
    state=ST_DIAG_READY;
    showMessage("F912 15 MIN","START C1 OK","Pierwszy odczyt...");
    return;
  }
  if (state != ST_WAIT_ODOMETER || !odoSchedule.waiting()) return; // unsolicited/late replies never change mileage.
  printHex("RX F912: ",data,length);
  uint32_t raw=0;
  switch(tbodo::parse(data,length,raw)) {
    case tbodo::Reply::Valid:
      odometerRaw=raw;
      odometerKm=odometerRaw/200.0;
      for (unsigned i=0;i<4;++i) lastOdoBytes[i]=uint8_t(raw>>(24-8*i));
      onOdometerReadOk();
      break;
    case tbodo::Reply::Negative:
      stopDiagnosticPolling("F912 NRC"); break;
    case tbodo::Reply::Invalid:
      ++traceBadChecksum;
      stopDiagnosticPolling("F912 INVALID"); break;
    case tbodo::Reply::Unexpected:
      stopDiagnosticPolling("F912 OTHER DID"); break;
  }
}

// ============================================================
// PROCESS RX
// ============================================================

void processRx()
{
  uint8_t local[RX_PACKET_MAX];
  size_t len=0;
  bool pending=false;
  portENTER_CRITICAL(&rxMux);
  if (rxCount)
  {
    const RxPacket& packet = rxQueue[rxTail];
    len = packet.size;
    memcpy(local, packet.data, len);
    rxTail = (uint8_t)((rxTail + 1) % RX_CAPACITY);
    rxCount--;
    pending=true;
  }
  portEXIT_CRITICAL(&rxMux);
  // Grace retains ST_WAIT_SPEED; parse only normally matched replies.
  // During closure discard queued FIFO and do not return credits.
  if (!pending || diagnosticsPaused || bleGapDisconnectSeen) return;
  diagLog(EV_RX_FRAME,diagFrameCode(local,len,false),(uint16_t)len);

  // Preserve the known working 23.11 single-packet [01 01] decoder
  // and its raw KWP fallback. Never silently accept a continuation.
  if (len >= 3 && local[0] == 0x01 && local[1] == 0x01)
  {
    Serial.println("RX ITS: single packet, remove [01 01]");
    handleKwpFrame(local + 2, len - 2);
  }
  else if (len >= 2 && local[0] == 0x00 && local[1] >= 0x02)
  {
    stopDiagnosticPolling("ITS MULTIPACKET");
  }
  else
  {
    Serial.println("RX ITS: raw or unsupported packet header");
    handleKwpFrame(local, len);
  }

  // Each parsed packet frees one slot; only now return ONE credit.
  if (!diagnosticsPaused)
  {
    portENTER_CRITICAL(&rxMux);
    if (creditsToReturn < RX_CAPACITY) creditsToReturn++;
    portEXIT_CRITICAL(&rxMux);
  }
}

// ============================================================
// PROCESS CREDIT
// ============================================================

void processCredits()
{
  uint32_t count=0;
  bool rejected=false, overflow=false, malformed=false;
  portENTER_CRITICAL(&creditMux);
  count = creditReceivedPending;
  creditReceivedPending = 0;
  rejected = creditRejected;
  creditRejected = false;
  overflow = creditCounterOverflow;
  creditCounterOverflow = false;
  malformed=creditMalformed;creditMalformed=false;
  portEXIT_CRITICAL(&creditMux);
  if (rejected)
  {
    diagLog(EV_CREDIT_RX,0xFF);
    itsPeerClosed = true;
    if (bleClosePending || bleCloseUnconfirmed) itsCloseResult = ITS_CLOSE_PEER;
    else if (!diagnosticsPaused) stopDiagnosticPolling("CREDIT CLOSED");
    return;
  }
  if (diagnosticsPaused) return;
  if(malformed){stopDiagnosticPolling("CREDIT FORMAT");return;}

  // Never cap the additive balance at 255: only the individual credit
  // characteristic value is one byte. Stop on genuine int32 overflow.
  if (overflow || tachoCredits < 0 ||
      count > (2147483647UL - (uint32_t)tachoCredits))
  {
    stopDiagnosticPolling("CREDIT OVERFLOW");
    return;
  }
  if (count)
  {
    tachoCredits += (int32_t)count;
    diagCreditGranted+=count;
    diagLog(EV_CREDIT_RX,(uint16_t)(count>65535?65535:count));
    Serial.printf("CREDIT ledger granted=%lu used=%lu balance=%d\n",
       (unsigned long)diagCreditGranted,(unsigned long)diagCreditUsed,tachoCredits);
    // Experimental diagnostic stop, not a protocol limit. Never fabricate/clip credits.
    if(!tbgatt::creditWithinBudget(tachoCredits)){stopDiagnosticPolling("CREDIT >4096 TEST");return;}
    Serial.printf("RX credits +%lu total=%d\\n",
                  (unsigned long)count, tachoCredits);
    if (transportConfigured && tachoCredits > 0 && !firstReadSent && state==ST_DIAG_SETUP)
    {
      state = ST_DIAG_READY;
      diagReadyMs = millis();
      showDiagReady();
    }
  }
}

// ============================================================
// RETURN CREDIT
// ============================================================

void processCreditReturn()
{
  if (diagnosticsPaused || !transportConfigured) return;
  uint8_t count=0;
  portENTER_CRITICAL(&rxMux);
  count = creditsToReturn;
  creditsToReturn = 0;
  portEXIT_CRITICAL(&rxMux);
  if (count && client != nullptr && client->isConnected())
  {
    if (!giveCreditsToTacho(count))
      stopDiagnosticPolling("CREDIT TX FAIL");
  }
}

// ============================================================
// BUTTON
// ============================================================

bool pressed(
  uint8_t pin,
  bool& lastState,
  uint32_t& changeMs
)
{
  bool nowState =
    digitalRead(pin);

  uint32_t now =
    millis();


  if (nowState != lastState &&
      now - changeMs >= DEBOUNCE_MS)
  {
    changeMs = now;

    lastState =
      nowState;


    if (nowState == LOW)
      return true;
  }


  return false;
}


// ============================================================
// COMPLETE START
// ============================================================

bool startEverything()
{
  odoSchedule.reset();
  startup.reset();
  sessionSecurityFault=false;
  odoLastShownSec=UINT32_MAX;
  // Jedna proba polaczenia = jeden zestaw licznikow.
  portENTER_CRITICAL(&rxMux);
  traceFifoCb = 0;
  rxHead = rxTail = rxCount = 0;
  rxQueueOverflow = false;
  creditsToReturn = 0;
  portEXIT_CRITICAL(&rxMux);
  portENTER_CRITICAL(&creditMux);
  traceCreditCb = 0;
  creditReceivedPending = 0;
  creditCounterOverflow = false;
  creditRejected = false;
  creditMalformed=false;
  portEXIT_CRITICAL(&creditMux);
  diagCreditGranted=diagCreditUsed=0;
  gattTransportFailed=false;gattAwaitStackGap=false;bleCloseWriteStarted=false;
  disconnected = false;
  expectedDisconnect = false;
  diagnosticsPaused = false;
  bleWasConnected = false;
  bleGapDisconnectSeen = false;
  bleLastGapDisconnectMs = 0;
  bleLastGapReason = -1;
  bleClosePending = false;
  bleCloseUnconfirmed = false;
  bleCloseStartedMs = 0;
  bleGapCommandPending = false;
  bleGapCommandAt = 0;
  itsCloseResult = ITS_CLOSE_NONE;
  itsOpenAttempted = false;
  itsPeerClosed = false;
  creditWaitStartedMs = 0;
  creditWaitActive = false;
  f902HealthProbePending = false;
  traceParseCount = 0;
  traceBadChecksum = 0;
  traceF902TxOk = 0;
  traceF902RxOk = 0;
  traceF902Late = 0;
  traceF902ChecksumBad = 0;
  traceF902Unexpected = 0;
  traceF902LastRttMs = 0;
  traceF902MaxRttMs = 0;
  f902GraceUntilMs = 0;
  f902TimeoutLastValidAgeMs = 0;
  traceF912TxOk = 0;
  traceStartTxOk = 0;
  traceSecureOk = false;
  hasOdometer = false;
  speedPollingEnabled = false;
  speedValid = false;
  speedTimedOut = false;
  speedPayloadInvalid = false;
  manualOdoPending = false;
  speedStaleDrawn = false;
  speedLastNrc = 0;
  speedRaw = 0;
  speedKmh = 0.0f;
  speedLastOkMs = 0;
  nextSpeedRequestAt = 0;
  speedReplies = 0;
  dailyDriveEnabled = false;
  dailyDriveValid = false;
  dailyDriveMinutes = 0;
  nextDailyDriveAtMs = 0;
  dailyDriveTxCount = dailyDriveRxCount = 0;
  restProbeDisplayUntilMs = 0;
  restProbePending = false;
  restAutoAttempted = false;
  restManualInFlight = false;
  restStartValid = false;
  strcpy(restStartLocalText, "--:--");
  speedRetryPending = false;
  speedRetryAt = 0;
  speedRetryAttempts = 0;
  overspeedActive = false;
  overspeedStartedAtMs = 0;
  overspeedLastShownSec = 0xFFFFFFFFUL;
  periodicOdoInFlight = false;
  nextOdoRequestAt = 0;
  nextTimeSyncAtMs = 0;

  tachoCredits = 0;

  transportConfigured = false;
  scanNotFound = false;
  blePairingFailed = false;
  lastScanElapsedMs = 0;
  lastScanDevices = 0;
  lastScanRounds = 0;

  firstReadSent = false;

  fallbackStartCommUsed = false;

  retryOdometerPending = false;


  if(!diagStart()) {
    diagnosticsPaused=true;state=ST_ERROR;diagShowIdle();return false;
  }
  diagLog(EV_SCAN_BEGIN);
  const bool found=findTachograph();
  diagLog(EV_SCAN_RESULT,found?1:0,lastScanRounds);
  if (!found)
  {
    if (failedConnectAttempts < 3) failedConnectAttempts++;
    nextManualAttemptAt = millis() + (15000UL << (failedConnectAttempts - 1));
    state = ST_ERROR;
    diagnosticsPaused=true;
    diagReason("SCAN NIE ZNAL.");diagLog(EV_FAULT);
    diagFinish(!diagPriorDirty,diagPriorDirty&&diagArchiveValid);
    showMessage(
      "SE5000 NIE ZNAL.",
      String("Skan ") + lastScanRounds +
        "/3: " + (lastScanElapsedMs / 1000) + "s",
      String("BLE dev: ") + lastScanDevices,
      "CONF=LOG",
      "BACK=retry"
    );
    return false;
  }


  if (!connectTachograph())
  {
    state = ST_ERROR;
    blePairingFailed = true;
    if (failedConnectAttempts < 3) failedConnectAttempts++;
    nextManualAttemptAt = millis() + (15000UL << (failedConnectAttempts - 1));
    if (client != nullptr && (client->isConnected() || bleWasConnected))
      beginControlledBleClose("BLE/SECURITY FAILED");
    else {
      diagnosticsPaused=true;bleCloseUnconfirmed=true;
      diagReason("CONNECT NIEPEWNY");diagLog(EV_FAULT);diagFinish(false);
    }

    showMessage(
      "TrackBox G2",
      "BLE / Security",
      "FAILED",
      "CONF=LOG",
      "Brak auto-retry"
    );
    return false;
  }


  diagLog(EV_ITS_SETUP,0,0xFFFF);
  const bool itsOk=setupDiagnosticTransport();
  diagLog(EV_ITS_SETUP,0,itsOk?1:0);
  if (!itsOk)
  {
    state = ST_ERROR;
    if (failedConnectAttempts < 3) failedConnectAttempts++;
    nextManualAttemptAt = millis() + (15000UL << (failedConnectAttempts - 1));
    beginControlledBleClose("DIAG SETUP FAILED");

    showMessage(
      "TrackBox G2",
      "DIAG transport",
      "FAILED",
      "BACK=retry"
    );

    return false;
  }


  failedConnectAttempts = 0;
  nextManualAttemptAt = 0;
  return true;
}


// ============================================================
// RESTART CONNECTION
// ============================================================

void restartConnection()
{
  if(sessionSecurityFault){showMessage("BLE AUTH STOP","Retry zablokowane","CONF=LOG","Nie resetuj tacho");return;}
  if(gattBusy()||gattTransportFailed){showMessage("GATT STOP","Retry zablokowane","CONF=LOG","Nie resetuj tacho");return;}
  Serial.println("=== MANUAL RESTART CONNECTION ===");

  if (f902GraceUntilMs != 0)
  {
    showMessage("BLE WAIT", "F902 grace active", "Nie lacze ponownie");
    return;
  }
  if (bleClosePending || bleCloseUnconfirmed)
  {
    showMessage("BLE STOP", bleClosePending ? "Czekam na GAP" : "Brak potw. GAP",
                "Retry ZABLOKOWANY", "Nie resetuj tacho");
    return;
  }

  if (failedConnectAttempts >= 3 ||
      (nextManualAttemptAt != 0 && (int32_t)(millis() - nextManualAttemptAt) < 0))
  {
    showMessage("BLE STOP", failedConnectAttempts >= 3 ? "Limit 3 prob" : "Przerwa przed BACK",
                "Bez auto-retry");
    return;
  }
  if (client != nullptr)
  {
    if (client->isConnected())
    {
      // First BACK only requests a controlled close; it NEVER immediately
      // deletes the client or starts a new connection.
      beginControlledBleClose("MANUAL BACK");
      showMessage("BLE CLOSING", "ITS + GAP stop", "Czekam na potw.",
                  "BACK po 60 s");
      return;
    }
    if (bleWasConnected && (!bleGapDisconnectSeen ||
        (itsOpenAttempted && itsCloseResult != ITS_CLOSE_ATT_OK && itsCloseResult != ITS_CLOSE_PEER)))
    {
      bleCloseUnconfirmed = true;
      showMessage("BLE STOP", "ITS/GAP niepewne", "Retry ZABLOKOWANY");
      return;
    }
    if (bleWasConnected &&
        (uint32_t)(millis() - bleLastGapDisconnectMs) <
          BLE_RECONNECT_COOLDOWN_MS)
    {
      const uint32_t remaining =
        (BLE_RECONNECT_COOLDOWN_MS -
         (uint32_t)(millis() - bleLastGapDisconnectMs) + 999UL) / 1000UL;
      showMessage("BLE COOLDOWN", "Potw. rozlaczenie",
                  String("BACK za ") + remaining + " s", "Bez auto-retry");
      return;
    }
    // Delete only after confirmed GAP disconnect (or never connected).
    if (!NimBLEDevice::deleteClient(client))
    {
      showMessage("BLE STOP", "deleteClient FAILED", "Retry ZABLOKOWANY");
      bleCloseUnconfirmed = true;
      return;
    }
    client = nullptr;
  }

  diagService = nullptr;
  diagFifo = nullptr;
  diagCredits = nullptr;
  if(diagPermitBack())startEverything();
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  delay(500);


  // ========================================================
  // GPIO
  // ========================================================

  pinMode(
    PIN_CONFIRM,
    INPUT_PULLUP
  );

  pinMode(
    PIN_BACK,
    INPUT_PULLUP
  );

  pinMode(
    PIN_ENC_PUSH,
    INPUT_PULLUP
  );

  pinMode(
    PIN_ENC_A,
    INPUT_PULLUP
  );

  pinMode(
    PIN_ENC_B,
    INPUT_PULLUP
  );


  // ========================================================
  // OLED
  // ========================================================

  Wire.setPins(
    PIN_SDA,
    PIN_SCL
  );

  Wire.begin();

  Wire.setClock(100000);


  oled.setI2CAddress(
    0x3C << 1
  );

  oled.begin();

  // Norway: standard time UTC+1, daylight-saving time UTC+2.
  // No network is needed for the timezone conversion.
  setenv("TZ", "CET-1CEST,M3.5.0/2,M10.5.0/3", 1);
  tzset();

  // Minimal recovery path only. Holding encoder PUSH during RESET
  // switches back to the previous OTA-capable app partition.
  // Normal startup executes the historical BLE/F912 code unchanged.
  if (digitalRead(PIN_ENC_PUSH) == LOW)
  {
    showMessage(
      "TrackBox RECOVERY",
      "Powrot do OTA...",
      "pusc PUSH"
    );

    delay(500);

    const esp_partition_t* otherApp =
      esp_ota_get_next_update_partition(nullptr);

    if (otherApp != nullptr &&
        esp_ota_set_boot_partition(otherApp) == ESP_OK)
    {
      delay(300);
      ESP.restart();
    }

    showMessage(
      "TrackBox RECOVERY",
      "Blad partycji",
      "RESET = test"
    );

    while (true)
      delay(100);
  }


  diagBoot();
  // Diagnostic build identity; boot never starts a BLE session.
  // No Wi-Fi or new diagnostic identifiers are initialized in normal mode.
  showMessage(
    "TrackBox G2",
    "REC 27.15",
    "INIT + F912 15MIN",
    "BLE TEST"
  );
  delay(1200);

  showMessage(
    "TrackBox G2 ODO",
    "Start..."
  );


  // ========================================================
  // BLE
  // ========================================================

  Serial.println();
  Serial.println(
    "======================================"
  );

  Serial.println(
    " TrackBox Gen2 - SE5000 F912 TEST"
  );

  Serial.println(
    "======================================"
  );


  NimBLEDevice::init(
    LOCAL_NAME
  );


  NimBLEDevice::setMTU(
    247
  );


  NimBLEDevice::setPower(
    3
  );


  // Bonding + Secure Connections
  NimBLEDevice::setSecurityAuth(true,true,true); // bonding, MITM, LE secure connections


  // Numeric comparison mozliwe
  NimBLEDevice::setSecurityIOCap(
    BLE_HS_IO_DISPLAY_YESNO
  );


  Serial.print(
    "NimBLE version: "
  );

  Serial.println(
    NimBLEDevice::getVersion()
  );


  Serial.print(
    "Local BLE name: "
  );

  Serial.println(
    LOCAL_NAME
  );


  delay(300);
  // Boot is receive-idle only. A held button at boot is not a new press.
  lastBack=digitalRead(PIN_BACK);
  lastConfirm=digitalRead(PIN_CONFIRM);
  lastEncoderPush=digitalRead(PIN_ENC_PUSH);
  diagnosticsPaused=true;state=ST_ERROR;
  diagShowIdle();
}


// ============================================================
// LOOP
// ============================================================

void consumeGapDisconnect()
{
  if (!disconnected) return;
  odoSchedule.stop();
  startup.stop();
  disconnected = false;
  abandonGattOnGap();
  diagLog(EV_GAP_EVENT,(uint16_t)bleLastGapReason,(uint16_t)itsCloseResult);
  const bool hadClose = bleClosePending || bleCloseUnconfirmed;
  bleClosePending = false;
  bleGapCommandPending = false;
  diagnosticsPaused = true;
  speedPollingEnabled = false;
  speedValid = false;
  overspeedActive = false;
  overspeedLastShownSec = 0xFFFFFFFFUL;
  f902GraceUntilMs = 0;
  f902HealthProbePending = false;
  transportConfigured = false;
  state = ST_ERROR;
  expectedDisconnect = false;
  if(bleLastGapReason==0x205 || bleLastGapReason==0x206 || bleLastGapReason==0x20E)
    sessionSecurityFault=true;
  if(sessionSecurityFault) {
    bleCloseUnconfirmed=true;
    if(!diagRtc.reason[0])diagReason("BLE AUTH / GAP");
    diagLog(EV_FAULT);
    // Preserve the original TIMEOUT reason plus GAP code; never open another
    // session after an authentication failure until reviewed.
    diagFinish(false);
    showMessage("BLE AUTH STOP",String("GAP: ")+bleLastGapReason,
                "CONF=LOG","Bez ponawiania");
    return;
  }
  const bool itsSafe = !gattTransportFailed && (!itsOpenAttempted || itsCloseResult == ITS_CLOSE_ATT_OK ||
                       itsCloseResult == ITS_CLOSE_PEER);
  // Local GAP event must NOT unlock failed or unknown ITS close.
  if (!itsSafe || (!hadClose && itsOpenAttempted))
  {
    bleCloseUnconfirmed = true;
    if(!diagRtc.reason[0])diagReason("NIEOCZEKIWANY GAP");
    diagLog(EV_FAULT);diagFinish(false);
    Serial.printf("BLE GAP reason=%d, ITS close unknown: retry LOCKED\n", (int)bleLastGapReason);
    showMessage("BLE STOP", "GAP OK / ITS FAIL", "Retry ZABLOKOWANY", "CONF=LOG");
    return;
  }
  bleCloseUnconfirmed = false;
  diagFinish(true);
  Serial.printf("BLE GAP reason=%d, ITS result=%d; manual cooldown 60s\n",
                (int)bleLastGapReason, (int)itsCloseResult);
  showMessage("BLE CLOSED", itsCloseResult == ITS_CLOSE_ATT_OK ? "ITS ATT OK / GAP OK" : "GAP OK",
              "BACK po 60 s", "Bez auto-retry");
}

void loop()
{
  serviceGattWrite();
  consumeGapDisconnect();

  // No second GATT write or response timeout until ATT completes.
  if(gattBusy()) {
    if(diagnosticsPaused && pressed(PIN_CONFIRM,lastConfirm,confirmChangeMs))diagShowLog();
    delay(2); return;
  }
  if(rxQueueOverflow && !diagnosticsPaused)stopDiagnosticPolling("RX QUEUE FULL");
  processCredits();
  processRx();
  if(gattBusy())return;
  processCreditReturn();
  if(gattBusy())return;
  consumeGapDisconnect();
  diagRecorderService();
  if(diagRunActive && !diagStorageOk && !diagnosticsPaused)
    stopDiagnosticPolling("REC NVS FAIL");

  const uint32_t now=millis();
  // A zero-credit balance in the 15-minute idle period is not a fault.
  // Only wait for credits when an actual scheduled read is due.
  if(!diagnosticsPaused && transportConfigured && !startup.waiting() && odoSchedule.due(now) && tachoCredits<=0) {
    if(!creditWaitActive) {creditWaitActive=true; creditWaitStartedMs=now;}
    else if(uint32_t(now-creditWaitStartedMs)>=tbodo::CREDIT_TIMEOUT_MS)
      stopDiagnosticPolling("ITS CREDIT STALL");
  } else creditWaitActive=false;

  if(!diagnosticsPaused && state==ST_WAIT_STARTCOMM &&
      uint32_t(now-requestStartMs)>=tbodo::START_TIMEOUT_MS) {
    diagLog(EV_TIMEOUT,0x81);
    stopDiagnosticPolling("START COMM TIMEOUT");
  }
  if(!diagnosticsPaused && state==ST_WAIT_ODOMETER &&
      uint32_t(now-requestStartMs)>=tbodo::RESPONSE_TIMEOUT_MS) {
    diagLog(EV_TIMEOUT,0xF912);
    stopDiagnosticPolling("F912 TIMEOUT");
  }
  serviceControlledBleClose();
  if(gattBusy())return;

  // Buttons never request an extra reading. BACK is the existing
  // manual connection/controlled close path. CONF only shows stopped logs.
  if(pressed(PIN_CONFIRM,lastConfirm,confirmChangeMs) && diagnosticsPaused)diagShowLog();
  if(pressed(PIN_BACK,lastBack,backChangeMs)) {restartConnection(); return;}

  if(!diagnosticsPaused && transportConfigured && tachoCredits>0) {
    if(state==ST_DIAG_READY && startup.mayStart() &&
        uint32_t(now-diagReadyMs)>=tbodo::ITS_SETTLE_MS) {
      if(!sendInitialCommunication())stopDiagnosticPolling("START COMM TX FAIL");
    } else if((state==ST_DIAG_READY || state==ST_ODOMETER_OK) &&
        startup.ready(now) && odoSchedule.due(now)) {
      if(!sendOdometerRequest())stopDiagnosticPolling("F912 TX FAIL");
    }
  }
  if(gattBusy())return;

  if(!diagnosticsPaused && state==ST_ODOMETER_OK &&
      odoSchedule.secondsLeft(now)!=odoLastShownSec)showOdometerOnly();

  delay(2);
}
