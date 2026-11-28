#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>

// OBD-II J1979 (11-bit CAN) + NEO-M8N + Serial2 binary Model A v4
// Recovery terjadwal: kegagalan init CAN/GPS dan putus NAV-PVT
// Target: Arduino Mega 2560, SparkFun GNSS v2.x, autowp MCP2515
// UART0: USB debug 115200; UART2: binary 115200; UART3: GPS_BAUD
// Wire: MCP2515 CS=7 MOSI=51 MISO=50 SCK=52; GPS TX->RX3(15), RX<-TX3(14)
// Binary TX2 pin16 -> RX downstream (level-shift for 3.3V MCU).

const uint32_t GPS_BAUD = 9600; // preferred baud; detect 9600/38400/115200 if mismatched
const uint8_t NAVIGATION_HZ = 1; // Change to 5 with GPS_BAUD=38400 if needed
const uint32_t LINK_BAUD = 115200;
const uint32_t REQUEST_MS = 400;
const uint32_t SNAPSHOT_MS = 1000;
const uint32_t STATUS_MS = 5000;
const uint32_t MONITOR_MS = 4000;
const uint32_t GPS_FRESH_MS = 3000;
const uint32_t CAN_FRESH_MS = 5000;
const uint8_t CAN_CS = 7;
// Timeout bertingkat dan cooldown: hindari retry pada setiap iterasi loop.
const uint32_t INIT_RETRY_MS = 30000UL;
const uint32_t GPS_PVT_LOST_MS = 30000UL; // setelah 30 s tanpa PVT: reinit GPS
const uint32_t GPS_WARNING_MS = 10000UL;  // diagnostik saja, tidak reinit
const uint32_t GPS_BAUD_PROBE_TIMEOUT_MS = 700UL;
const uint8_t GPS_MAX_CONSECUTIVE_FAILURES = 5;
const uint8_t CAN_MAX_CONSECUTIVE_FAILURES = 5;
// 0 = tanpa batas; batas retry tetap dapat direset dengan upload/reset MCU
const uint32_t GPS_RETRY_PAUSE_MS = 120000UL;
const uint32_t CAN_RETRY_PAUSE_MS = 120000UL;


MCP2515 can(CAN_CS);
SFE_UBLOX_GNSS gnss;
struct can_frame txFrame, rxFrame;

const uint8_t PID_COUNT = 7;
const uint8_t pidList[PID_COUNT] = {0x5E, 0x0C, 0x0D, 0x05, 0x5C, 0xA6, 0x2F};
enum {FUEL_RATE=0, RPM=1, SPEED=2, COOLANT=3, OIL=4, ODO=5, FUEL_LEVEL=6};
const uint8_t pidDataBytes[PID_COUNT] = {2,2,1,1,1,4,1};
uint8_t nextPid=0;

bool gpsConfigured=false, canConfigured=false;
uint32_t lastRequest=0, lastSnapshot=0, lastStatus=0, lastMonitor=0;
uint32_t lastPvt=0, lastCanResponse=0;
bool havePvt=false;
uint16_t canRaw16[PID_COUNT] = {0}; // Raw 16-bit for 5E, 0C; remaining bytes below
uint8_t canRaw8[PID_COUNT] = {0};
uint32_t canOdoRaw=0;
uint32_t lastPidMs[PID_COUNT] = {0};
uint8_t seenMask=0;
uint16_t canTxErrors=0, canRxErrors=0, uartDrops=0, canRxCount=0;
uint16_t canOverflowCount=0;
uint8_t currentCanErrors=0;
uint8_t sequenceNo=0;
uint32_t binarySent=0;
bool pendingGPS=false, pendingCAN=false, pendingStatus=false;
uint32_t snapshotTime=0, statusTime=0;
// Semua umur dihitung dari millis(), dengan pengurangan unsigned untuk rollover.
uint32_t lastGpsAttempt=0, lastCanAttempt=0, gpsReadySince=0;
uint32_t detectedGPSBaud=0;
uint16_t gpsRetryCount=0, canRetryCount=0;
uint16_t gpsInitFailures=0, canInitFailures=0, gpsStaleEvents=0;
uint8_t gpsConsecutiveFailures=0, canConsecutiveFailures=0;
uint32_t gpsBackoffUntil=0, canBackoffUntil=0;
uint8_t gpsLastError=0, canLastError=0;
bool gpsRecovering=false, canRecovering=false;


struct GpsCache {
  int32_t lat, lon, altMm, speedMmS;
  uint16_t year;
  uint8_t month, day, hour, minute, second;
  uint8_t fix, siv;
  bool fixOK, dateOK, timeOK;
  uint32_t hAccMm, vAccMm; // Estimated position accuracy (mm)
  int32_t headingE5;       // headMot, degrees * 1e5 (course over ground)
  uint32_t speedAccMmS;    // sAcc, mm/s
  uint16_t pDopCenti;     // pDOP * 100
} gps = {};

// --- Small endian-independent payload writer (no packed structs) ---
struct Writer {
  uint8_t bytes[64];
  uint8_t length;
  Writer(): length(0) {}
  void u8(uint8_t n) { if(length < sizeof(bytes)) bytes[length++]=n; }
  void u16(uint16_t n) { u8(n & 255); u8(n >> 8); }
  void u32(uint32_t n) { u16(n & 65535UL); u16(n >> 16); }
  void i32(int32_t n) { u32((uint32_t)n); }
};

uint16_t crcAdd(uint16_t crc, uint8_t value) {
  crc ^= ((uint16_t)value << 8);
  for(uint8_t i=0;i<8;i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

// Header AA 55; CRC-16/CCITT-FALSE over version..payload (initial FFFF)
// Frame = 2 header + 1 ver + 1 type + 1 seq + 1 length + 4 uptime + payload + 2 crc
bool sendFrame(uint8_t type, const Writer &w, uint32_t timestamp) {
  const uint8_t frameSize = (uint8_t)(12 + w.length);
  // TX buffer ATmega2560 is typically 64 B. Largest v4 frame = 56 B.
  if (Serial2.availableForWrite() < frameSize) return false;
  uint8_t head[8] = {4, type, sequenceNo, w.length,
                     (uint8_t)(timestamp), (uint8_t)(timestamp >> 8),
                     (uint8_t)(timestamp >> 16), (uint8_t)(timestamp >> 24)};
  uint16_t crc=0xFFFF;
  for(uint8_t i=0;i<8;i++) crc=crcAdd(crc,head[i]);
  for(uint8_t i=0;i<w.length;i++) crc=crcAdd(crc,w.bytes[i]);
  Serial2.write((uint8_t)0xAA);
  Serial2.write((uint8_t)0x55);
  Serial2.write(head,sizeof(head));
  Serial2.write(w.bytes,w.length);
  Serial2.write((uint8_t)crc);
  Serial2.write((uint8_t)(crc >> 8));
  sequenceNo++;
  binarySent++;
  return true;
}

bool isLeap(uint16_t y) { return (y%4==0) && (y%100!=0 || y%400==0); }
uint8_t monthDays(uint16_t y, uint8_t m) {
  const uint8_t d[12]={31,28,31,30,31,30,31,31,30,31,30,31};
  if(m<1 || m>12) return 0;
  return (m==2 && isLeap(y)) ? 29 : d[m-1];
}
void toWIB(uint16_t &y,uint8_t &mo,uint8_t &d,uint8_t &h) {
  h += 7;
  if(h >= 24) {
    h -= 24;
    if(++d > monthDays(y,mo)) {
      d=1;
      if(++mo>12) {mo=1; y++;}
    }
  }
}

bool gpsFresh(uint32_t now) {return havePvt && (uint32_t)(now-lastPvt)<=GPS_FRESH_MS;}
bool canFresh(uint32_t now) {return canRxCount && (uint32_t)(now-lastCanResponse)<=CAN_FRESH_MS;}
uint8_t validMask(uint32_t now) {
  uint8_t mask=0;
  for(uint8_t i=0;i<PID_COUNT;i++)
    if((seenMask & (1<<i)) && ((uint32_t)(now-lastPidMs[i])<=CAN_FRESH_MS)) mask |= (1<<i);
  return mask;
}
uint16_t pidAge(uint8_t i, uint32_t now) {
  if(!(seenMask & (1<<i))) return 0xFFFF;
  uint32_t age=now-lastPidMs[i];
  return age>=65535UL ? 65535 : (uint16_t)age;
}

// Error GPS: 0 OK, 1 UART not detected, 2 UBX config, 3 rate, 4 PVT config,
//            5 PVT timeout, 6 retry backoff. Error CAN: 0 OK, 1 bitrate, 2 mode.
// CATATAN: GNSS library calls saat init dapat blocking. Retry diberi cooldown.
void setupCAN() {
  canConfigured = false;
  canLastError = 0;
  seenMask = 0; // data PID lama tidak boleh dianggap fresh setelah reset controller
  lastCanResponse = 0;
  memset(lastPidMs, 0, sizeof(lastPidMs));
  // Master SPI ATmega2560 wajib pin 53 sebagai OUTPUT.
  pinMode(53, OUTPUT);
  digitalWrite(53, HIGH);
  SPI.begin();
  can.reset();
  if (can.setBitrate(CAN_500KBPS, MCP_16MHZ) != MCP2515::ERROR_OK) {
    canLastError = 1;
    return;
  }
  if (can.setNormalMode() != MCP2515::ERROR_OK) {
    canLastError = 2;
    return;
  }
  currentCanErrors = can.getErrorFlags();
  canConfigured = true;
}

void setupGPS() {
  gpsConfigured = false;
  gpsLastError = 0;
  // Tidak mengubah baud modul; hanya menemukan baud yang sudah dipakai.
  const uint32_t candidates[3] = {GPS_BAUD, 38400UL, 115200UL};
  bool found = false;
  for (uint8_t i = 0; i < 3; ++i) {
    bool duplicate = false;
    for (uint8_t j = 0; j < i; ++j)
      if (candidates[i] == candidates[j]) duplicate = true;
    if (duplicate) continue;
    Serial3.end();
    Serial3.begin(candidates[i]);
    while (Serial3.available()) Serial3.read();
    Serial.print(F("[GPS] Probe baud "));
    Serial.println(candidates[i]);
    if (gnss.begin(Serial3, GPS_BAUD_PROBE_TIMEOUT_MS)) {
      detectedGPSBaud = candidates[i];
      found = true;
      break;
    }
  }
  if (!found) { gpsLastError = 1; return; }
  if (!gnss.setUART1Output(COM_TYPE_UBX)) { gpsLastError = 2; return; }
  if (!gnss.setNavigationFrequency(NAVIGATION_HZ)) { gpsLastError = 3; return; }
  if (!gnss.setAutoPVT(true)) { gpsLastError = 4; return; }
  // Tidak aktifkan NAV-SAT. 'false' dari disable tidak dianggap fatal:
  // fitur bisa sudah nonaktif sebelumnya.
  gnss.setAutoNAVSAT(false);
  gpsConfigured = true;
  gpsReadySince = millis();
  havePvt = false; // tunggu frame PVT baru sebelum mempublikasikan posisi
  lastPvt = 0;
  Serial.print(F("[GPS] Ready | UART="));
  Serial.print(detectedGPSBaud);
  Serial.print(F(" | NAV-PVT="));
  Serial.println(NAVIGATION_HZ);
}

// Deadline test yang aman untuk millis() rollover dalam interval < 2^31 ms.
bool reached(uint32_t now, uint32_t deadline) {
  return (int32_t)(now - deadline) >= 0;
}

void countGpsFailure(uint32_t now) {
  if (gpsInitFailures < 65535U) gpsInitFailures++;
  if (gpsConsecutiveFailures < 255) gpsConsecutiveFailures++;
  if (gpsConsecutiveFailures >= GPS_MAX_CONSECUTIVE_FAILURES) {
    gpsBackoffUntil = now + GPS_RETRY_PAUSE_MS;
    gpsConsecutiveFailures = 0;
    Serial.println(F("[RECOVERY] GPS cooldown 120 s"));
  }
}
void countCanFailure(uint32_t now) {
  if (canInitFailures < 65535U) canInitFailures++;
  if (canConsecutiveFailures < 255) canConsecutiveFailures++;
  if (canConsecutiveFailures >= CAN_MAX_CONSECUTIVE_FAILURES) {
    canBackoffUntil = now + CAN_RETRY_PAUSE_MS;
    canConsecutiveFailures = 0;
    Serial.println(F("[RECOVERY] CAN cooldown 120 s"));
  }
}

void recoverSystems(uint32_t now) {
  // GPS sudah terkonfigurasi, tetapi tidak pernah menghasilkan PVT setelah
  // 30 s sejak init, atau PVT tiba-tiba terputus selama 30 s.
  if (gpsConfigured) {
    uint32_t age = havePvt ? (uint32_t)(now - lastPvt)
                           : (uint32_t)(now - gpsReadySince);
    if (age >= GPS_PVT_LOST_MS) {
      gpsConfigured = false;
      havePvt = false;
      gpsLastError = 5;
      if (gpsStaleEvents < 65535U) gpsStaleEvents++;
      Serial.println(F("[RECOVERY] NAV-PVT timeout; invalidate GPS"));
      // Retry on following scheduling opportunity, not in this branch.
    }
  }

  if (!gpsConfigured && (uint32_t)(now - lastGpsAttempt) >= INIT_RETRY_MS &&
      reached(now, gpsBackoffUntil)) {
    lastGpsAttempt = now;
    gpsRecovering = true;
    if (gpsRetryCount < 65535U) gpsRetryCount++;
    Serial.println(F("[RECOVERY] GPS initialization"));
    setupGPS();
    gpsRecovering = false;
    if (gpsConfigured) { gpsConsecutiveFailures = 0; gpsLastError = 0; }
    else countGpsFailure(millis());
  }

  now = millis(); // GPS setup may have blocked: refresh clock before CAN
  if (!canConfigured && (uint32_t)(now - lastCanAttempt) >= INIT_RETRY_MS &&
      reached(now, canBackoffUntil)) {
    lastCanAttempt = now;
    canRecovering = true;
    if (canRetryCount < 65535U) canRetryCount++;
    Serial.println(F("[RECOVERY] CAN initialization"));
    setupCAN();
    canRecovering = false;
    if (canConfigured) { canConsecutiveFailures = 0; canLastError = 0; }
    else countCanFailure(millis());
  }
}

void requestPid(uint8_t pid) {
  if(!canConfigured) return;
  txFrame.can_id=0x7DF; txFrame.can_dlc=8;
  memset(txFrame.data,0,8);
  txFrame.data[0]=2; txFrame.data[1]=1; txFrame.data[2]=pid;
  if(can.sendMessage(&txFrame)!=MCP2515::ERROR_OK) canTxErrors++;
}

void readCAN() {
  if(!canConfigured) return;
  for(uint8_t n=0;n<8;n++) {
    MCP2515::ERROR e=can.readMessage(&rxFrame);
    if(e==MCP2515::ERROR_NOMSG) break;
    if(e!=MCP2515::ERROR_OK) {canRxErrors++;break;}
    if(rxFrame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) continue;
    uint32_t id=rxFrame.can_id & CAN_SFF_MASK;
    if(id<0x7E8 || id>0x7EF || rxFrame.can_dlc<4) continue;
    uint8_t len=rxFrame.data[0];
    if((len & 0xF0) || len<3 || (uint16_t)(len+1)>rxFrame.can_dlc) continue;
    if(rxFrame.data[1]!=0x41) continue;
    uint8_t p=rxFrame.data[2];
    for(uint8_t i=0;i<PID_COUNT;i++) {
      if(pidList[i]!=p || len<(uint8_t)(2+pidDataBytes[i])) continue;
      if(i==FUEL_RATE || i==RPM) canRaw16[i]=((uint16_t)rxFrame.data[3]<<8)|rxFrame.data[4];
      else if(i==ODO) canOdoRaw=((uint32_t)rxFrame.data[3]<<24)|((uint32_t)rxFrame.data[4]<<16)|((uint32_t)rxFrame.data[5]<<8)|rxFrame.data[6];
      else canRaw8[i]=rxFrame.data[3];
      uint32_t now=millis();
      lastPidMs[i]=now; seenMask |= (1<<i);
      lastCanResponse=now; canRxCount++;
      break;
    }
  }
}

void readGPS() {
  if (!gpsConfigured) return;
  gnss.checkUblox();
  if (gnss.getPVT(0)) {
    const UBX_NAV_PVT_data_t &p = gnss.packetUBXNAVPVT->data;
    gps.lat = p.lat; gps.lon = p.lon;
    gps.altMm = p.hMSL; gps.speedMmS = p.gSpeed;
    gps.hAccMm = p.hAcc; gps.vAccMm = p.vAcc;
    gps.headingE5 = p.headMot;
    gps.speedAccMmS = p.sAcc;
    gps.pDopCenti = p.pDOP;
    gps.year = p.year; gps.month = p.month; gps.day = p.day;
    gps.hour = p.hour; gps.minute = p.min; gps.second = p.sec;
    gps.fix = p.fixType; gps.siv = p.numSV;
    gps.fixOK = p.flags.bits.gnssFixOK;
    gps.dateOK = p.valid.bits.validDate;
    gps.timeOK = p.valid.bits.validTime;
    havePvt = true;
    lastPvt = millis();
    gnss.flushPVT();
  }
}

// PROTOKOL v4 - GPS type 0x01: payload 44 bytes, little-endian
// offset  0: lat i32 (1e-7 deg), 4: lon i32 (1e-7 deg)
// offset  8: altitude i32 (mm), 12: ground speed i32 (mm/s)
// offset 16: WIB year u16, 18..22: month,day,hour,minute,second u8
// offset 23: fixType u8, 24: numSV u8
// offset 25: hAcc u32 (mm), 29: vAcc u32 (mm)
// offset 33: headMot i32 (degrees * 1e5), 37: sAcc u32 (mm/s)
// offset 41: pDOP u16 (value * 100), 43: flags u8
// flags: bit0 PVT fresh, bit1 position valid, bit2 datetime valid,
//        bit3 accuracy metrics available (fresh, valid fix)
// NOTE: heading is movement direction, unreliable when stationary.
bool sendGPS(uint32_t now) {
  Writer w;
  uint8_t flags = 0;
  const bool pvt = gpsFresh(now);
  const bool pos = pvt && gps.fixOK && (gps.fix == 2 || gps.fix == 3 || gps.fix == 4);
  const bool dt = pvt && gps.dateOK && gps.timeOK && gps.year >= 2000 &&
    gps.month >= 1 && gps.month <= 12 && gps.day >= 1 &&
    gps.day <= monthDays(gps.year, gps.month) && gps.hour < 24 &&
    gps.minute < 60 && gps.second <= 60;
  if (pvt) flags |= 1;
  if (pos) flags |= 2;
  if (dt) flags |= 4;
  if (pos) flags |= 8;
  uint16_t y = gps.year;
  uint8_t mo = gps.month, d = gps.day, h = gps.hour;
  if (dt) toWIB(y, mo, d, h);
  w.i32(pos ? gps.lat : 0); w.i32(pos ? gps.lon : 0);
  w.i32(pos ? gps.altMm : 0); w.i32(pos ? gps.speedMmS : 0);
  w.u16(dt ? y : 0); w.u8(dt ? mo : 0); w.u8(dt ? d : 0);
  w.u8(dt ? h : 0); w.u8(dt ? gps.minute : 0); w.u8(dt ? gps.second : 0);
  w.u8(pvt ? gps.fix : 0); w.u8(pvt ? gps.siv : 0);
  w.u32(pos ? gps.hAccMm : 0); w.u32(pos ? gps.vAccMm : 0);
  w.i32(pos ? gps.headingE5 : 0);
  w.u32(pos ? gps.speedAccMmS : 0);
  w.u16(pvt ? gps.pDopCenti : 0);
  w.u8(flags);
  return sendFrame(0x01, w, now);
}

// CAN payload: 27 bytes; raw units as J1979; 7 age fields in ms (u16)
// fuelRate raw u16, RPM raw u16, speed u8, coolant raw u8,
// oil raw u8, odometer raw u32, fuelLevel raw u8, fresh mask u8,
// ages seven u16: FFFF = never measured/too old for field.
bool sendCAN(uint32_t now) {
  Writer w;
  w.u16(canRaw16[FUEL_RATE]); w.u16(canRaw16[RPM]);
  w.u8(canRaw8[SPEED]); w.u8(canRaw8[COOLANT]); w.u8(canRaw8[OIL]);
  w.u32(canOdoRaw); w.u8(canRaw8[FUEL_LEVEL]); w.u8(validMask(now));
  for(uint8_t i=0;i<PID_COUNT;i++) w.u16(pidAge(i,now));
  return sendFrame(0x02,w,now);
}

#ifdef __AVR__
extern char __heap_start, *__brkval;
int freeRAM() {char top;return (int)(&top - (__brkval ? __brkval : &__heap_start));}
#else
int freeRAM(){return -1;}
#endif

// STATUS payload 18 bytes: uptime u32; freeRAM u16;
// flags u16; canTxErrors u16; canRxErrors u16; canOverflow u16;
// uartDrops u16; successful CAN replies u16.
// flags bit0 GPS configured; 1 PVT fresh; 2 position valid; 3 time valid;
// 4 accuracy valid; 5 CAN configured; 6 CAN response fresh;
// 7 MCP2515 error flags nonzero. This is health, not proof of ECU support.
bool sendStatus(uint32_t now) {
  Writer w;
  uint16_t flags=0;
  bool pvt=gpsFresh(now);
  if(gpsConfigured) flags|=1;
  if(pvt) flags|=2;
  if(pvt && gps.fixOK && (gps.fix==2 || gps.fix==3 || gps.fix==4)) flags|=4;
  if(pvt && gps.dateOK && gps.timeOK) flags|=8;
  if(pvt && gps.fixOK && (gps.fix==2 || gps.fix==3 || gps.fix==4)) flags|=16;
  if(canConfigured) flags|=32;
  if(canFresh(now)) flags|=64;
  if(currentCanErrors) flags|=128;
  // v4 extended STATUS flags; payload unchanged (18 B).
  if(!gpsConfigured) flags|=0x0100; // GPS init/transport fault
  if(!canConfigured) flags|=0x0200; // MCP init fault
  if(gpsConfigured && !gpsFresh(now) &&
     ((havePvt && (uint32_t)(now-lastPvt)>=GPS_WARNING_MS) ||
      (!havePvt && (uint32_t)(now-gpsReadySince)>=GPS_WARNING_MS)))
    flags|=0x0400; // PVT missing for >=10s
  if(canConfigured && !canFresh(now)) flags|=0x0800; // no recent ECU reply
  w.u32(now); w.u16((uint16_t)freeRAM()); w.u16(flags);
  w.u16(canTxErrors); w.u16(canRxErrors); w.u16(canOverflowCount);
  w.u16(uartDrops); w.u16(canRxCount);
  return sendFrame(0x03,w,now);
}

void print2(uint8_t n) {if(n<10)Serial.print('0');Serial.print(n);}
void printCoord(int32_t c) {
  if(c<0)Serial.print('-');
  uint32_t a=c<0 ? (uint32_t)(-(int64_t)c) : (uint32_t)c;
  Serial.print(a/10000000UL); Serial.print('.');
  uint32_t f=a%10000000UL;
  for(uint32_t div=1000000UL;div;div/=10) Serial.print((f/div)%10);
}
void printCANValue(uint8_t i,uint32_t now) {
  if(!(validMask(now)&(1<<i))) {Serial.print(F("-- (stale/none)"));return;}
  switch(i) {
    case FUEL_RATE: Serial.print(canRaw16[i]*0.05f,2);Serial.print(F(" L/h"));break;
    case RPM: Serial.print(canRaw16[i]/4.0f,2);Serial.print(F(" rpm"));break;
    case SPEED: Serial.print(canRaw8[i]);Serial.print(F(" km/h"));break;
    case COOLANT: Serial.print((int)canRaw8[i]-40);Serial.print(F(" C"));break;
    case OIL: Serial.print((int)canRaw8[i]-40);Serial.print(F(" C"));break;
    case ODO: Serial.print(canOdoRaw/10);Serial.print('.');Serial.print(canOdoRaw%10);Serial.print(F(" km"));break;
    case FUEL_LEVEL: Serial.print(round(canRaw8[i]*100/255));Serial.print(F(" %"));break;
  }
  Serial.print(F(" (age "));Serial.print(pidAge(i,now));Serial.print(F("ms)"));
}
void monitor(uint32_t now) {
  Serial.println();Serial.println(F("=========== OBD + GNSS | MODEL A ==========="));
  Serial.print(F("UPTIME   : "));Serial.print(now/1000);Serial.print(F("s  | RAM: "));Serial.print(freeRAM());Serial.println(F("B"));
  Serial.print(F("GPS      : "));Serial.print(gpsConfigured ? F("CONFIG OK") : F("INIT ERROR"));
  Serial.print(F(" | PVT: "));Serial.print(gpsFresh(now) ? F("FRESH") : F("MISSING/STALE"));
  Serial.print(F(" | FIX: "));Serial.println((gpsFresh(now) && gps.fixOK) ? F("YES") : F("NO"));
  if(gpsFresh(now)) {
    Serial.print(F("POSITION : "));
    if(gps.fixOK && (gps.fix==2 || gps.fix==3 || gps.fix==4)) {
      printCoord(gps.lat);Serial.print(F(", "));printCoord(gps.lon);
      Serial.print(F(" | GPS "));Serial.print(gps.speedMmS*0.0036f,2);Serial.println(F(" km/h"));
    } else Serial.println(F("waiting for fix"));
    Serial.print(F("TIME WIB : "));
    if(gps.dateOK && gps.timeOK && gps.year>=2000 && gps.month>=1 && gps.month<=12 &&
       gps.day>=1 && gps.day<=monthDays(gps.year,gps.month) && gps.hour<24) {
      uint16_t y=gps.year;uint8_t mo=gps.month,d=gps.day,h=gps.hour;
      toWIB(y,mo,d,h);
      print2(d);Serial.print('/');print2(mo);Serial.print('/');Serial.print(y);Serial.print(' ');
      print2(h);Serial.print(':');print2(gps.minute);Serial.print(':');print2(gps.second);Serial.println(F(" UTC+7"));
    } else Serial.println(F("not valid"));
  }
  Serial.print(F("HEADING  : "));
  if (gpsFresh(now) && gps.fixOK && gps.speedMmS >= 500) {
    Serial.print(gps.headingE5 / 100000.0f, 2);
    Serial.println(F(" deg (course over ground)"));
  } else Serial.println(F("-- (no fix / low speed)"));
  Serial.print(F("SPEED ACC: "));
  if (gpsFresh(now) && gps.fixOK) {
    Serial.print(gps.speedAccMmS * 0.0036f, 2);
    Serial.println(F(" km/h (estimate)"));
  } else Serial.println(F("--"));
  Serial.print(F("PDOP     : "));
  if (gpsFresh(now)) Serial.println(gps.pDopCenti / 100.0f, 2);
  else Serial.println(F("--"));
  Serial.print(F("SATS PVT : "));
  if (gpsFresh(now)) Serial.println(gps.siv);
  else Serial.println(F("--"));
  Serial.print(F("ACCURACY : "));
  if (gpsFresh(now) && gps.fixOK && (gps.fix == 2 || gps.fix == 3 || gps.fix == 4)) {
    Serial.print(F("H est. ")); Serial.print(gps.hAccMm / 1000.0f, 2);
    Serial.print(F(" m | V est. ")); Serial.print(gps.vAccMm / 1000.0f, 2);
    Serial.println(F(" m (receiver estimate)"));
  } else Serial.println(F("unavailable (no valid fix)"));
  Serial.print(F("GPS UART : ")); Serial.print(detectedGPSBaud);
  Serial.print(F(" | GPS init err=")); Serial.print(gpsLastError);
  Serial.print(F(" | retry=")); Serial.print(gpsRetryCount);
  Serial.print(F(" | stale=")); Serial.println(gpsStaleEvents);
  Serial.print(F("CAN      : "));Serial.print(canConfigured ? F("CONFIG OK") : F("INIT ERROR"));
  Serial.print(F(" | ECU: "));Serial.print(canFresh(now) ? F("RESPONDING") : F("NO RECENT REPLY"));
  Serial.print(F(" | MCP EFLG: 0x"));Serial.println(currentCanErrors,HEX);
  const __FlashStringHelper *names[PID_COUNT]={F("FuelRate"),F("RPM"),F("Speed"),F("Coolant"),F("OilTemp"),F("Odometer"),F("FuelLevel")};
  for(uint8_t i=0;i<PID_COUNT;i++) {
    Serial.print(F("  "));Serial.print(names[i]);Serial.print(F(" : "));
    printCANValue(i,now);Serial.println();
  }
  Serial.print(F("CAN INIT : err=")); Serial.print(canLastError);
  Serial.print(F(" | retry=")); Serial.print(canRetryCount);
  Serial.print(F(" | failures=")); Serial.println(canInitFailures);
  Serial.print(F("LINK TX  : "));Serial.print(binarySent);Serial.print(F(" packets | dropped: "));Serial.println(uartDrops);
  Serial.print(F("ERRORS   : CAN TX="));Serial.print(canTxErrors);
  Serial.print(F(" RX="));Serial.print(canRxErrors);
  Serial.print(F(" OVF="));Serial.println(canOverflowCount);
  Serial.println(F("============================================"));
}

void pollCanHealth() {
  if(!canConfigured) return;
  currentCanErrors=can.getErrorFlags();
  if(currentCanErrors & 0xC0) { // RX0OVR=0x40 RX1OVR=0x80
    canOverflowCount++;
    can.clearRXnOVRFlags();
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(LINK_BAUD);
  Serial.println(F("OBD-II + NEO-M8N | Serial2 Binary Model A"));
  Serial.print(F("CAN 11-bit 500kbps, MCP crystal 16MHz | GPS Serial3 "));
  Serial.println(GPS_BAUD);
  Serial.print(F("GNSS NAV-PVT: ")); Serial.print(NAVIGATION_HZ);
  Serial.println(F(" Hz | Binary protocol v4"));
  setupCAN();
  lastCanAttempt = millis();
  if (!canConfigured) countCanFailure(lastCanAttempt);
  setupGPS();
  lastGpsAttempt = millis();
  if (!gpsConfigured) countGpsFailure(lastGpsAttempt);
  Serial.print(F("CAN init: "));Serial.println(canConfigured ? F("OK") : F("FAIL"));
  Serial.print(F("GPS init: "));Serial.println(gpsConfigured ? F("OK") : F("FAIL"));
  uint32_t now=millis();
  lastRequest=lastSnapshot=lastStatus=lastMonitor=now;
}

void loop() {
  readGPS();
  readCAN();
  uint32_t now=millis();
  recoverSystems(now);
  now = millis(); // recovery calls can block; use current clock
  if(canConfigured && (uint32_t)(now-lastRequest)>=REQUEST_MS) {
    lastRequest=now;requestPid(pidList[nextPid]);nextPid=(nextPid+1)%PID_COUNT;
  }
  if((uint32_t)(now-lastSnapshot)>=SNAPSHOT_MS) {
    lastSnapshot=now;
    if(pendingGPS) uartDrops++;
    if(pendingCAN) uartDrops++;
    snapshotTime=now;
    pendingGPS=true;
    pendingCAN=true;
  }
  if((uint32_t)(now-lastStatus)>=STATUS_MS) {
    lastStatus=now;
    pollCanHealth();
    if(pendingStatus) uartDrops++;
    statusTime=now;
    pendingStatus=true;
  }
  // One packet attempt per loop: never block CAN/GPS for serial output.
  // In case the TX buffer is full, retry in the next loop iteration.
  if(pendingGPS) {
    if(sendGPS(snapshotTime)) pendingGPS=false;
  } else if(pendingCAN) {
    if(sendCAN(snapshotTime)) pendingCAN=false;
  } else if(pendingStatus) {
    if(sendStatus(statusTime)) pendingStatus=false;
  }
  if((uint32_t)(now-lastMonitor)>=MONITOR_MS) {
    lastMonitor=now;monitor(now);
  }
}
