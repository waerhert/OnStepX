// -------------------------------------------------------------------------------------------------
// WAERHERT boot-time absolute-encoder readout + optional zero over CAN (READ/CONFIG side channel;
// NEVER motion). Uses OnStepX's CanPlus (CAN_ESP32 / on-chip TWAI) -- the same controller the
// firmware owns; this file only registers RX callbacks and sends read/zero requests, it never
// installs/touches TWAI directly.
//
//   RA  = 42AIM15 (CANopen, node 1): read  SDO upload 0x6064:00 (Position Actual Value, int32 LE).
//                                    also  TPDO1 0x181 (position broadcast) + heartbeat 0x701 (NMT).
//                                    zero  SDO 0x260A:00 gear-numerator sentinel 60006 then 60016
//                                          -> position becomes the zero reference (manual 7, 42AIM15-cli).
//   DEC = MKS SERVO42D (id 2):       read  opcode 0x31 (cumulative encoder, signed 48-bit BE).
//                                    zero  opcode 0x92 "set current position as zero" (persists).
//
// Both zero operations are non-motion: they redefine the encoder origin, they do NOT command a move.
// Zeroing only happens when the general-purpose button (GPIO38, wired to GND) is HELD during boot.
//
// VERBOSE diagnostic build: logs raw reply bytes, NMT heartbeat state, the live TPDO1 position, the
// SDO position in counts + degrees, and retries the RA read to see if it settles after boot.
//
// Status-LED feedback (GPIO15):
//   1 long blink   = CAN driver not ready.   2 long blinks = no bus traffic heard.
//   per axis, RA first then DEC:  3 slow = OK,  10 rapid = failed.
//     read-only boot : OK  = a reply was received.
//     button-zero boot: OK = re-read is at the axis zero reference
//                            (DEC ~= 0; RA angle-within-turn ~= 0, i.e. 0 or one full rev 32768).
//
// Runs from a one-shot task scheduled by PIN_INIT so it fires after canPlus.init() in loop().
#include "../../Common.h"

#if PINMAP == WAERHERT

#include "../../lib/canPlus/CanPlus.h"
#include "../../lib/tasks/OnTask.h"

#define AIM15_NODE        1
#define AIM15_SDO_TX      (0x600 + AIM15_NODE)   // 0x601 request
#define AIM15_SDO_RX      (0x580 + AIM15_NODE)   // 0x581 response
#define AIM15_TPDO1       (0x180 + AIM15_NODE)   // 0x181 position broadcast (~100ms)
#define AIM15_HEARTBEAT   (0x700 + AIM15_NODE)   // 0x701 heartbeat (~1s), data[0]=NMT state
#define MKS_ID            2                       // DEC motor CAN id

#define ZERO_TOL          100                     // |encoder| within this of a zero reference = OK
#define AIM15_RESOLUTION  32768                   // 42AIM15 = 15-bit single-turn encoder (counts/rev)
#define IDX_WINDOW        512                     // +/- counts around the single-turn wrap = PEC index band

static volatile bool    busSeen = false;
static volatile bool    raGot = false, decGot = false;
static volatile int32_t raPos = 0;
static volatile int64_t decPos = 0;
static volatile uint8_t raRaw[8]  = {0};          // last 0x581 SDO reply, raw
static volatile uint8_t decRaw[8] = {0};          // last id-2 reply, raw
static volatile int32_t tpdoPos = 0;              // live position from TPDO1 (0x181)
static volatile bool    tpdoGot = false;
static volatile uint8_t hbState = 0;              // NMT state from heartbeat (0x05=Operational,0x7F=Pre-Op)
static volatile bool    hbGot = false;

// TPDO1 (0x181): [int32 LE position][status...]; proves bus + gives a live position independent of SDO
static void onTpdo1(uint8_t d[8], uint8_t len) {
  busSeen = true;
  if (len >= 4) {
    tpdoPos = (int32_t)((uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24));
    tpdoGot = true;
  }
}

// Heartbeat (0x701): data[0] = NMT state (0x00 boot, 0x04 stopped, 0x05 operational, 0x7F pre-op)
static void onHeartbeat(uint8_t d[8], uint8_t len) {
  busSeen = true;
  if (len >= 1) { hbState = d[0]; hbGot = true; }
}

// 42AIM15 SDO read reply on 0x581: [0x43][0x64][0x60][sub][int32 LE position]
static void onAim15Reply(uint8_t d[8], uint8_t len) {
  UNUSED(len);
  for (int i = 0; i < 8; i++) raRaw[i] = d[i];
  if (d[0] == 0x43 && d[1] == 0x64 && d[2] == 0x60) {
    raPos = (int32_t)((uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24));
    raGot = true;
  }
}

// MKS 0x31 reply on id 2: [0x31][b1..b6 signed 48-bit BE][crc]
static void onMksReply(uint8_t d[8], uint8_t len) {
  UNUSED(len);
  for (int i = 0; i < 8; i++) decRaw[i] = d[i];
  if (d[0] == 0x31) {
    int64_t v = 0;
    for (int i = 1; i <= 6; i++) v = (v << 8) | d[i];
    if (v & 0x0000800000000000LL) v |= (int64_t)0xFFFF000000000000LL; // sign-extend 48->64
    decPos = v;
    decGot = true;
  }
}

// MKS frame CRC = (canId + sum(data bytes)) & 0xFF
static uint8_t mksCrc(uint8_t id, const uint8_t *data, uint8_t n) {
  uint16_t s = id;
  for (uint8_t i = 0; i < n; i++) s += data[i];
  return (uint8_t)(s & 0xFF);
}

static bool waitFlag(volatile bool &flag, uint32_t timeoutMs) {
  unsigned long t0 = millis();
  while (!flag && (millis() - t0) < timeoutMs) tasks.yield(1); // yield lets the CanESP task drain RX
  return flag;
}

static void copyRaw(volatile uint8_t *src, uint8_t *dst) { for (int i = 0; i < 8; i++) dst[i] = src[i]; }

// Blocking blinks so the status-LED task can't overwrite the pattern mid-pulse.
static void blink(int count, int onMs, int offMs) {
  pinMode(STATUS_LED_PIN, OUTPUT);
  for (int i = 0; i < count; i++) {
    digitalWrite(STATUS_LED_PIN, STATUS_LED_ON_STATE);   delay(onMs);
    digitalWrite(STATUS_LED_PIN, !STATUS_LED_ON_STATE);  delay(offMs);
  }
}

static void feedback(bool ok) {
  if (ok) blink(3, 250, 250);   // slow: success
  else    blink(10, 60, 60);    // rapid: failure
}

// A zeroed 42AIM15 reads 0x6064 at an integer number of turns: angle-within-turn ~= 0.
// (Its documented sentinel zero leaves 0x6064 = 32768 = one full rev = 360 deg == 0 deg,
//  matching the 42AIM15-cli reset-zero; a literal 0 is also angle 0.)
static bool aim15AtZero(int32_t p) {
  int32_t a = p % AIM15_RESOLUTION;
  if (a < 0) a += AIM15_RESOLUTION;
  return (a <= ZERO_TOL) || (a >= AIM15_RESOLUTION - ZERO_TOL);
}

static const char *nmtStr(uint8_t s) {
  switch (s) {
    case 0x00: return "boot";
    case 0x04: return "stopped";
    case 0x05: return "OPERATIONAL";
    case 0x7F: return "pre-op";
    default:   return "?";
  }
}

// One RA SDO read of 0x6064:00, with full raw + decoded logging. Returns true if a 0x43 reply came back.
static bool readAim15(int attempt) {
  uint8_t sdoRead[8] = {0x40, 0x64, 0x60, 0x00, 0, 0, 0, 0};
  raGot = false;
  canPlus.txWait();
  canPlus.writePacket(AIM15_SDO_TX, sdoRead, 8);
  canPlus.rxBurst(5000);
  bool got = waitFlag(raGot, 250);

  uint8_t r[8]; copyRaw(raRaw, r);
  char b[170];
  sprintf(b, "MSG: WAERHERT, RA try %d: got=%d raw=%02X %02X %02X %02X %02X %02X %02X %02X  pos=%ld (%.2f deg)  tpdo=%ld tpdoGot=%d  hb=0x%02X(%s)",
          attempt, got ? 1 : 0, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7],
          (long)raPos, (double)raPos * 360.0 / (double)AIM15_RESOLUTION,
          (long)tpdoPos, tpdoGot ? 1 : 0, hbState, nmtStr(hbState));
  VL(b);
  return got;
}

// One DEC read (MKS 0x31), with raw + decoded logging. Returns true if a 0x31 reply came back.
static bool readMks(int attempt) {
  uint8_t mks[2] = {0x31, 0};
  mks[1] = mksCrc(MKS_ID, mks, 1);
  decGot = false;
  canPlus.txWait();
  canPlus.writePacket(MKS_ID, mks, 2);
  canPlus.rxBurst(5000);
  bool got = waitFlag(decGot, 250);

  uint8_t r[8]; copyRaw(decRaw, r);
  char b[150];
  sprintf(b, "MSG: WAERHERT, DEC try %d: got=%d raw=%02X %02X %02X %02X %02X %02X %02X %02X  enc=%ld",
          attempt, got ? 1 : 0, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], (long)(int32_t)decPos);
  VL(b);
  return got;
}

// RA zero (non-motion): electronic-gear numerator sentinels 60006 then 60016 on 0x260A:00.
static void zeroAim15() {
  uint8_t s1[8] = {0x2B, 0x0A, 0x26, 0x00, 0x66, 0xEA, 0x00, 0x00}; // 0x260A:00 = 60006 (LE)
  uint8_t s2[8] = {0x2B, 0x0A, 0x26, 0x00, 0x70, 0xEA, 0x00, 0x00}; // 0x260A:00 = 60016 (LE)
  VLF("MSG: WAERHERT, RA  -> ZERO (0x260A numerator 60006, 60016)");
  canPlus.txWait(); canPlus.writePacket(AIM15_SDO_TX, s1, 8);
  delay(50);
  canPlus.txWait(); canPlus.writePacket(AIM15_SDO_TX, s2, 8);
}

// DEC zero (non-motion): MKS opcode 0x92 sets current position as zero; persists in the drive.
static void zeroMks() {
  uint8_t z[2] = {0x92, 0};
  z[1] = mksCrc(MKS_ID, z, 1);   // (2 + 0x92) & 0xFF = 0x94
  VLF("MSG: WAERHERT, DEC -> ZERO (opcode 0x92)");
  canPlus.txWait(); canPlus.writePacket(MKS_ID, z, 2);
}

static void waerhertEncoderTask() {
  VLF("MSG: WAERHERT, ===== boot encoder readout (CanPlus/CAN_ESP32 @ 500kbit) =====");
  VF("MSG: WAERHERT, CAN pins TX="); V(CAN_TX_PIN); VF(" RX="); VL(CAN_RX_PIN);

  if (!canPlus.ready) {
    VLF("ERR: WAERHERT, canPlus not ready (TWAI install/start failed)");
    blink(1, 900, 400);
    return;
  }
  VLF("MSG: WAERHERT, canPlus ready");

  // Latch the button now: held (GPIO38 -> GND, active low) means "zero the encoders this boot".
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  bool doZero = (digitalRead(BUTTON_PIN) == LOW);
  VF("MSG: WAERHERT, button (GPIO38) "); VL(doZero ? "HELD -> will zero encoders" : "released -> read-only");

  // Register broadcast + reply callbacks. TPDO1/heartbeat prove the live bus and give us NMT + a
  // second, independent position readout to compare against the SDO read.
  canPlus.callbackRegisterId(AIM15_TPDO1, onTpdo1);
  canPlus.callbackRegisterId(AIM15_HEARTBEAT, onHeartbeat);
  canPlus.callbackRegisterId(AIM15_SDO_RX, onAim15Reply);
  canPlus.callbackRegisterId(MKS_ID, onMksReply);

  if (!waitFlag(busSeen, 2000)) {
    VLF("ERR: WAERHERT, no bus traffic heard in 2000ms (wiring / termination / bus dead)");
    blink(2, 900, 400);
    return;
  }
  VF("MSG: WAERHERT, bus alive; heartbeat NMT="); V(hbState); VF(" ("); V(nmtStr(hbState)); VLF(")");

  // RA read with retries -- watch whether pos evolves from 0 to a real value as the drive settles,
  // and whether the live TPDO position agrees with the SDO read.
  VLF("MSG: WAERHERT, --- RA read diagnostics (5 tries) ---");
  bool raOk = false;
  for (int a = 1; a <= 5; a++) {
    if (readAim15(a)) { raOk = true; if (raPos != 0) break; }
    delay(400);
  }

  VLF("MSG: WAERHERT, --- DEC read ---");
  bool decOk = readMks(1);

  if (doZero) {
    if (raOk)  zeroAim15();
    if (decOk) zeroMks();
    delay(500);                                               // let the drives commit
    VLF("MSG: WAERHERT, re-reading after zero to confirm...");
    bool raOk2  = raOk  && readAim15(99);
    bool decOk2 = decOk && readMks(99);
    raOk  = raOk2  && aim15AtZero(raPos);                     // RA: angle-within-turn ~= 0
    decOk = decOk2 && (decPos <= ZERO_TOL && decPos >= -ZERO_TOL); // DEC: literal ~= 0
    VF("MSG: WAERHERT, zero result RA="); V(raOk ? "OK" : "FAIL");
    VF(" DEC="); VL(decOk ? "OK" : "FAIL");
  }

  feedback(raOk);
  delay(700);            // gap so the two axes' patterns are distinguishable
  feedback(decOk);
}

// Provider for OnStepX PEC (Pec.cpp, PEC_SENSE_ENCODER == ON): true while the 42AIM15 single-turn
// phase is within the index band straddling the wrap. Reads the passive TPDO feed only; OnStepX
// turns the rising edge into a once-per-rev worm index. READ-ONLY -- never commands motion.
bool pecEncoderIndexLevel() {
  if (!tpdoGot) return false;
  int32_t p = tpdoPos % AIM15_RESOLUTION;
  if (p < 0) p += AIM15_RESOLUTION;
  return (p < IDX_WINDOW) || (p >= AIM15_RESOLUTION - IDX_WINDOW);
}

// Scheduled from PIN_INIT (waerhertBoardInit); the tasks fire a few seconds into loop(),
// after telescope.init()/canPlus.init() have brought the CAN interface up.
void waerhertBootEncoderInit() {
  tasks.add(5000, 0, false, 7, waerhertEncoderTask, "EncRead");   // one-shot boot readout + optional zero
}

#endif
