// =============================================================================
//  AgriInverse — Solenoid Valve Node  (v4.5 — INA219 cell on VIN-)
//
//  CHANGES FROM v4.4
//  -----------------
//  1. CELL_ON_VIN_PLUS = 0: wiring is now the same as the AgriNode TX —
//       INA219 VIN+ = supply bus (charger OUT + ESP32 3V3 + LoRa + TB6612
//                     VCC + INA219 VCC + 12 V boost IN)
//       INA219 VIN- = LiFePO4 cell + ONLY
//  2. EMPTY_V raised 2.90 -> 3.00 V: the ESP32 and INA219 run straight
//     from the cell (no regulator) and the INA219 needs VCC >= 3.0 V.
//  3. GAUGE_VER bumped. Old saved gauge state (counted with the wrong
//     sign) is discarded on first boot and the gauge reseeds from cell
//     voltage — no manual NVS clear needed. The v4.3 "remMAh" key is
//     deleted instead of migrated.
//
//  CHANGES FROM v4.3  (battery measurement only — radio/mesh/valve logic
//  and the ack format are unchanged, so the gateway needs no update)
//  -----------------------------------------------------------------
//  1. Own INA219 register driver (Adafruit_INA219 removed).
//     - 128-sample averaging on shunt AND bus ADC: rejects the 12 V boost
//       converter's switching ripple, which aliased into the old 12-bit
//       single-sample readings as tens of mA of random error.
//     - Current is computed from the SHUNT VOLTAGE register (10 uV/LSB)
//       / R_SHUNT, not the CURRENT register. It does not depend on the
//       volatile calibration register, so a sensor brown-out can never
//       silently zero the current.
//     - Cell voltage is corrected for the shunt drop (bus + shunt), so
//       "bv" is the real cell voltage, not cell minus I*R.
//     - One setting (CELL_ON_VIN_PLUS) picks the wiring; the sign follows.
//     - Config register is checked every 10 s and rewritten if it was lost;
//       5 failed reads -> INA marked missing, retried every 30 s.
//  2. Valve pulse metered in a FAST mode (8-sample avg, ~4.3 ms) sampled
//     every 5 ms plus a 60 ms tail, then back to 128-sample slow mode.
//     Shunt clipping (pulse current above the INA219 range) is detected
//     and reported on serial.
//  3. Idle sampling every 250 ms instead of 1 s.
//  4. Self-calibrating gauge (same logic as the AgriNode TX gauge):
//     - 100 % anchored when V >= FULL_V and charge current tapered, 120 s
//     - 0 %   anchored when loaded V <= EMPTY_V at rest, 30 s
//     - real capacity LEARNED from one full -> empty run
//     - charge efficiency applied to charge current
//     - displayed % never rises while discharging / falls while charging,
//       moves max 1 %/min, holds 99 % until really full, 1 % until empty
//     - "~" on serial = not yet confirmed by a full or empty anchor
//  5. Boot OCV sanity check no longer runs while CHARGING (charging lifts
//     LiFePO4 voltage and used to reseed SoC to ~99 % on a daytime reboot).
//  6. NVS: v4.3's saved "remMAh" is migrated automatically.
//
//  Ack fields unchanged:
//     "bat" displayed SoC % (-1 if INA219 missing)
//     "ib"  battery current mA, smoothed (+ charging, - discharging)
//     "cs"  0 discharging, 1 charging, 2 full, 3 idle
//     "bv"  cell voltage (dropped automatically if the packet is too long)
//
//  Pins used:
//    LoRa  : SS 5, RST 14, DIO0 26 (+ VSPI 18/19/23)
//    Valve : AIN1 16, AIN2 17, BIN1 27, BIN2 32
//    INA219: SDA 21, SCL 22
//    TB6612: PWMA, PWMB, STBY -> 3.3V (hardwired), VM -> 12V boost
// =============================================================================

#include <SPI.h>
#include <LoRa.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPUpdate.h>
#include <Wire.h>

// =============================================================================
//  SECTION 1 — LoRa PINS & FREQUENCY
// =============================================================================

#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26
#define LORA_FREQ 433E6

// One LoRa packet = 255 bytes FIFO. We use 2 bytes for dest+src header.
#define LORA_MAX_BODY   253
// A relaying node appends "via":"DIdNN" (~14 bytes). Keep room for it so
// our ack still fits after being relayed.
#define RELAY_HEADROOM  16

// =============================================================================
//  SECTION 2 — NODE IDENTITY  (EDIT THESE PER PHYSICAL NODE)
// =============================================================================

#define NODE_ID  6   // Unique mesh/VId for physical valve controller 6
#define MY_VID   NODE_ID                                  // 1..15, unique per node
#define MY_DID   "DId6"                             // human-readable label
#define MY_FID   "cmswukkav000d420ine0pfxmw"         // farm id
#define MY_BID   "cmswuklzh000h420ih0axdrgj"         // block id
#define MY_UID   "66"                                // same across the whole farm

#define GATEWAY_ID  0xBB
#define BROADCAST   0xD1

// =============================================================================
//  SECTION 3 — TB6612FNG DUAL H-BRIDGE PINS
//
//  PWMA, PWMB and STBY are all tied DIRECTLY TO 3.3V in hardware.
//  IN1=IN2=LOW with PWM HIGH = "stop" mode (outputs OFF / high-Z), so the
//  valves are de-energised whenever both direction pins are LOW.
//
//  Recommended: 10k pull-downs from AIN1/AIN2/BIN1/BIN2 to GND so the
//  inputs are firmly LOW while the ESP32 is booting.
// =============================================================================

// Valve A
#define AIN1  16
#define AIN2  17

// Valve B
#define BIN1  27
#define BIN2  32

#define PULSE_MS 300
#define SAFE_MS  150

enum ValveState { VS_UNKNOWN = 0, VS_OPEN = 1, VS_CLOSED = 2 };
ValveState valveStateA = VS_UNKNOWN;
ValveState valveStateB = VS_UNKNOWN;

// =============================================================================
//  SECTION 3B — BATTERY MONITOR (INA219 direct driver + self-calibrating gauge)
//
//  Wiring (CELL_ON_VIN_PLUS = 0, same as the AgriNode TX):
//    Solar charger OUT + ──┐
//                          ├── supply bus ── INA219 VIN+ [shunt] VIN- ── fuse ── cell +
//    ESP32 3V3, SX1278 VCC,│
//    TB6612 VCC, INA219 VCC,
//    12 V boost IN ────────┘
//    Cell - ── common GND (charger -, boost -, ESP32, SX1278, TB6612, INA219)
//    INA219 SDA -> GPIO 21, SCL -> GPIO 22
//  The cell must be the ONLY thing on VIN-. If the charger connects
//  straight to the cell, charge current bypasses the shunt and the
//  reading never changes sign.
//
//  If your board is wired the other way (cell+ on VIN+, everything else
//  on VIN-), set CELL_ON_VIN_PLUS to 1.
//
//  Check: at night with no valve activity the serial line must show
//  DISCHARGING and I around -50..-100 mA; in sun it must show CHARGING.
//  If both show the same state, the charger is on the wrong side of
//  the shunt. If they are swapped, flip CELL_ON_VIN_PLUS.
// =============================================================================

#define I2C_SDA 21
#define I2C_SCL 22

#define CELL_ON_VIN_PLUS   0        // 0 = cell on VIN- (this board), 1 = cell on VIN+
#define INA_DEBUG          0        // 1 = print raw INA219 registers every 30 s

const float R_SHUNT_OHM       = 0.100f;  // R100 on the usual breakout
const float CURRENT_GAIN_TRIM = 1.000f;  // optional: (meter mA / shown mA)
const float SHUNT_OFFSET_MV   = 0.000f;  // optional: shunt mV shown with 0 A flowing

#define INA_ADDR        0x40       // A0 = A1 = GND
#define INA_REG_CONFIG  0x00
#define INA_REG_SHUNTV  0x01
#define INA_REG_BUSV    0x02

// CONFIG = BRNG | PG | BADC | SADC | MODE
//  SLOW: 16 V bus, PGA /8 (±320 mV = ±3.2 A on 0.1R), 128-sample average on
//        shunt and bus (68.1 ms each, ~136 ms per pair), shunt+bus continuous.
//  FAST: same range, shunt 8-sample average (4.26 ms), bus 9-bit (84 us).
#define INA_CFG_SLOW         0x1FFF
#define INA_CFG_FAST         0x185F
#define INA_SLOW_SETTLE_MS   150
#define INA_FAST_SETTLE_MS   6
#define SHUNT_CLIP_RAW       31900      // full scale is ±32000 (±320 mV)

bool     inaOk          = false;
bool     gaugeReady     = false;
bool     wireStarted    = false;
uint16_t inaCfgNow      = INA_CFG_SLOW;
uint8_t  inaFailCount   = 0;
bool     shuntClipped   = false;
int16_t  lastShuntRaw   = 0;
uint16_t lastBusRaw     = 0;

// --- Pack (single-cell LiFePO4). Capacity is only the starting value;
//     the real capacity is learned after one full -> empty run. ---
const float NOMINAL_CAPACITY_MAH = 6000.0f;
const float FULL_V               = 3.45f;  // full above this at low current
const float EMPTY_V              = 3.00f;  // 0 % under (resting) load — INA219 VCC min
const float FULL_TAPER_MA        = 150.0f; // |I| below this at FULL_V = tapered
const float FULL_HOLD_S          = 120.0f;
const float EMPTY_HOLD_S         = 30.0f;
const float CHARGE_EFFICIENCY    = 0.99f;

// "At rest" = no valve pulse. ESP32 + LoRa RX draw ~50-90 mA continuously.
const float RESTING_CURRENT_MA   = 150.0f;
const float OCV_MISMATCH_THRESHOLD_PERCENT = 25.0f;

const char*    BAT_NVS_NS = "socdata";
const uint32_t GAUGE_VER  = 0xBA770045UL;  // change -> gauge restarts clean

const unsigned long BAT_SAVE_INTERVAL_MS = 5UL * 60UL * 1000UL;
const unsigned long BAT_SAMPLE_MS        = 250;     // idle sampling
const unsigned long PULSE_SAMPLE_MS      = 5;       // during a valve pulse
const unsigned long POST_PULSE_MS        = 60;      // boost recovery tail
const unsigned long DISP_UPDATE_MS       = 60000;   // displayed % step period
const unsigned long INA_HEALTH_MS        = 10000;
const unsigned long INA_RETRY_MS         = 30000;
const unsigned long BAT_PRINT_MS         = 30000;

#define FL_SEEN_FULL    0x01UL   // full seen since last empty
#define FL_ANCHORED     0x02UL   // ever confirmed full/empty
#define FL_CAP_LEARNED  0x04UL   // capacity measured at least once

float    g_remain   = NAN;                    // mAh left
float    g_cap      = NOMINAL_CAPACITY_MAH;   // mAh (learned)
float    g_dis      = 0.0f;                   // net mAh out since last full
uint32_t g_flags    = 0;
int      g_disp     = -1;                     // displayed %
bool     g_fullNow  = false;
bool     g_emptyNow = false;
float    fullTimerS  = 0.0f;
float    emptyTimerS = 0.0f;

float lastCurrent_mA = 0.0f;   // internal sign: + discharge, - charge
float lastBatteryV   = 0.0f;   // cell voltage (shunt drop corrected)
unsigned long lastBatSampleMs = 0;
unsigned long lastBatSaveMs   = 0;
unsigned long lastBatPrintMs  = 0;
unsigned long lastDispMs      = 0;
unsigned long lastHealthMs    = 0;
unsigned long lastRetryMs     = 0;
int lastSavedDisp = -1;

// --- Charge status + reported current ---
const float CHG_THRESHOLD_MA = 20.0f;   // |I| below this = idle
const float IB_FILTER_ALPHA  = 0.05f;   // EMA on 250 ms samples (~5 s)
float ibFiltered_mA = 0.0f;             // internal sign: + discharge, - charge

enum ChargeState { CS_DISCHARGING = 0, CS_CHARGING = 1, CS_FULL = 2, CS_IDLE = 3 };

// LiFePO4 resting voltage -> % (first guess / sanity check only)
const float OCV_V[]   = { 2.50f, 2.90f, 3.00f, 3.10f, 3.20f, 3.22f,
                          3.25f, 3.26f, 3.27f, 3.28f, 3.30f, 3.32f,
                          3.33f, 3.35f, 3.40f };
const float OCV_PCT[] = {   0.f,   5.f,   9.f,  14.f,  17.f,  20.f,
                           30.f,  40.f,  50.f,  60.f,  70.f,  80.f,
                           90.f,  99.f, 100.f };
const int OCV_N = sizeof(OCV_V) / sizeof(OCV_V[0]);

float ocvToSoC(float v) {
    if (v <= OCV_V[0])         return 0.0f;
    if (v >= OCV_V[OCV_N - 1]) return 100.0f;
    for (int i = 1; i < OCV_N; i++) {
        if (v <= OCV_V[i]) {
            float t = (v - OCV_V[i - 1]) / (OCV_V[i] - OCV_V[i - 1]);
            return OCV_PCT[i - 1] + t * (OCV_PCT[i] - OCV_PCT[i - 1]);
        }
    }
    return 100.0f;
}

// ---------------- INA219 low level ----------------

bool inaWrite(uint8_t reg, uint16_t val) {
    Wire.beginTransmission(INA_ADDR);
    Wire.write(reg);
    Wire.write((uint8_t)(val >> 8));
    Wire.write((uint8_t)(val & 0xFF));
    return Wire.endTransmission() == 0;
}

bool inaRead(uint8_t reg, uint16_t& out) {
    Wire.beginTransmission(INA_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom((uint8_t)INA_ADDR, (uint8_t)2) != 2) return false;
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    out = ((uint16_t)hi << 8) | lo;
    return true;
}

// Write CONFIG and verify by read-back (also proves the chip is there).
bool inaSetConfig(uint16_t cfg) {
    if (!inaWrite(INA_REG_CONFIG, cfg)) return false;
    uint16_t rb = 0;
    if (!inaRead(INA_REG_CONFIG, rb) || rb != cfg) return false;
    inaCfgNow = cfg;
    return true;
}

void inaUseFast() {
    if (!inaOk) return;
    if (inaSetConfig(INA_CFG_FAST)) delay(INA_FAST_SETTLE_MS);
}

void inaUseSlow() {
    if (!inaOk) return;
    inaSetConfig(INA_CFG_SLOW);
}

// One reading. vCell = real cell voltage, iMa: + discharging, - charging.
bool inaSample(float& vCell, float& iMa) {
    uint16_t sh = 0, bus = 0;
    if (!inaRead(INA_REG_SHUNTV, sh) || !inaRead(INA_REG_BUSV, bus)) {
        if (++inaFailCount >= 5) {
            inaOk = false;
            Serial.println("⚠️ INA219 stopped responding — battery reporting disabled (bat:-1)");
        }
        return false;
    }
    inaFailCount = 0;

    int16_t s = (int16_t)sh;
    lastShuntRaw = s;
    lastBusRaw   = bus;
    if (s >= SHUNT_CLIP_RAW || s <= -SHUNT_CLIP_RAW) shuntClipped = true;

    float vsh_mV = (float)s * 0.01f - SHUNT_OFFSET_MV;          // 10 uV / LSB
    float vbus   = (float)(bus >> 3) * 0.004f;                  // 4 mV / LSB
    float i      = (vsh_mV / R_SHUNT_OHM) * CURRENT_GAIN_TRIM;  // mV / ohm = mA

#if CELL_ON_VIN_PLUS
    // Positive shunt = VIN+ -> VIN- = cell -> load = discharging.
    // Bus is measured at VIN-, so add the shunt drop back for the cell.
    iMa   = i;
    vCell = vbus + vsh_mV / 1000.0f;
#else
    // Positive shunt = load/charger node -> cell = charging.
    // Bus is measured at VIN- = cell, already the true cell voltage.
    iMa   = -i;
    vCell = vbus;
#endif
    return true;
}

// ---------------- Gauge ----------------

int batteryPct() {
    return (inaOk && gaugeReady && g_disp >= 0) ? g_disp : -1;
}

float batterySoCRaw() {
    if (!gaugeReady || isnan(g_remain)) return -1.0f;
    return g_remain / g_cap * 100.0f;
}

ChargeState chargeState() {
    float i = ibFiltered_mA;   // + discharge, - charge
    if (g_disp >= 99 && lastBatteryV >= FULL_V &&
        fabsf(i) < FULL_TAPER_MA && i < CHG_THRESHOLD_MA) return CS_FULL;
    if (i < -CHG_THRESHOLD_MA) return CS_CHARGING;
    if (i >  CHG_THRESHOLD_MA) return CS_DISCHARGING;
    return CS_IDLE;
}

void saveBattery() {
    if (!gaugeReady || isnan(g_remain)) return;
    Preferences p;
    p.begin(BAT_NVS_NS, false);
    p.putUInt ("gv",   GAUGE_VER);
    p.putFloat("rem",  g_remain);
    p.putFloat("cap",  g_cap);
    p.putFloat("dis",  g_dis);
    p.putUInt ("flg",  g_flags);
    p.putInt  ("disp", g_disp);
    p.end();
    lastSavedDisp = g_disp;
    lastBatSaveMs = millis();
}

void maybeSaveBattery() {
    if (!gaugeReady) return;
    bool changed     = (g_disp != lastSavedDisp);
    bool timeElapsed = (millis() - lastBatSaveMs) >= BAT_SAVE_INTERVAL_MS;
    if (changed || timeElapsed) saveBattery();
}

// Phone-style displayed percentage. force = jump straight to target.
void updateDisplayPct(bool force) {
    if (!gaugeReady || isnan(g_remain)) return;

    int target = (int)lroundf(g_remain / g_cap * 100.0f);
    if (target >= 100 && !(g_fullNow || (g_disp == 100 && g_remain >= 0.99f * g_cap)))
        target = 99;                      // 100 % only when really full
    if (target <= 0 && !g_emptyNow)
        target = 1;                       // 0 % only at real cutoff

    if (force || g_disp < 0) {
        g_disp = target;
    } else {
        int step = target - g_disp;
        if (ibFiltered_mA >  CHG_THRESHOLD_MA && step > 0) step = 0;  // discharging: never up
        if (ibFiltered_mA < -CHG_THRESHOLD_MA && step < 0) step = 0;  // charging: never down
        if (step >  1) step =  1;
        if (step < -1) step = -1;
        g_disp += step;
    }
    g_disp = constrain(g_disp, 0, 100);
}

// One Coulomb-counting step. Integrates over the real elapsed time since
// the previous call (trapezoidal). Safe to call at any rate.
void updateBattery() {
    if (!inaOk) return;

    float v, i;
    if (!inaSample(v, i)) return;

    unsigned long now = millis();
    float dtS = (now - lastBatSampleMs) / 1000.0f;
    lastBatSampleMs = now;

    float avg = 0.5f * (i + lastCurrent_mA);
    lastCurrent_mA = i;
    lastBatteryV   = v;

    if (!gaugeReady) return;

    float dq = avg * dtS / 3600.0f;            // mAh, + = out of the cell
    if (dq >= 0.0f) {
        g_remain -= dq;
        g_dis    += dq;
    } else {
        g_remain -= dq * CHARGE_EFFICIENCY;    // adds charge
        g_dis    += dq * CHARGE_EFFICIENCY;
        if (g_dis < 0.0f) g_dis = 0.0f;
    }
    if (g_remain > g_cap) g_remain = g_cap;
    if (g_remain < 0.0f)  g_remain = 0.0f;

    // Anchors only from slow (averaged) samples, never during a pulse.
    if (inaCfgNow != INA_CFG_SLOW) return;

    // ---- 100 %: CV voltage reached and current tapered off ----
    bool fullCond = (v >= FULL_V) && (fabsf(i) < FULL_TAPER_MA) && (i < CHG_THRESHOLD_MA);
    if (fullCond) {
        fullTimerS += dtS;
        if (fullTimerS >= FULL_HOLD_S) {
            if (!g_fullNow) {
                g_fullNow = true;
                g_remain  = g_cap;
                g_dis     = 0.0f;
                g_flags  |= FL_SEEN_FULL | FL_ANCHORED;
                Serial.println("🔋 Full anchor — gauge set to 100 %");
                saveBattery();
            }
            g_remain = g_cap;
            g_dis    = 0.0f;
        }
    } else {
        fullTimerS = 0.0f;
        g_fullNow  = false;
    }

    // ---- 0 %: cutoff voltage under resting load; learn capacity ----
    bool emptyCond = (v <= EMPTY_V) && (i > 0.0f) && (i < RESTING_CURRENT_MA);
    if (emptyCond) {
        emptyTimerS += dtS;
        if (emptyTimerS >= EMPTY_HOLD_S) {
            if (!g_emptyNow) {
                g_emptyNow = true;
                if ((g_flags & FL_SEEN_FULL) && g_dis > 0.25f * g_cap) {
                    float learned = g_dis;
                    if (g_flags & FL_CAP_LEARNED) g_cap = 0.7f * g_cap + 0.3f * learned;
                    else                          g_cap = learned;
                    g_cap = constrain(g_cap, 0.25f * NOMINAL_CAPACITY_MAH,
                                             4.00f * NOMINAL_CAPACITY_MAH);
                    g_flags |= FL_CAP_LEARNED;
                    Serial.printf("🔋 Capacity learned: %.0f mAh\n", g_cap);
                }
                g_flags &= ~FL_SEEN_FULL;
                g_flags |= FL_ANCHORED;
                Serial.println("🔋 Empty anchor — gauge set to 0 %");
                g_remain = 0.0f;
                saveBattery();
            }
            g_remain = 0.0f;
        }
    } else {
        emptyTimerS = 0.0f;
        g_emptyNow  = false;
    }
}

// Load saved state (or seed from OCV). Called once, on the first
// successful INA219 start.
void gaugeRestore(float vBoot, float iBoot) {
    Preferences p;
    p.begin(BAT_NVS_NS, false);
    bool hasNew = (p.getUInt("gv", 0) == GAUGE_VER);
    if (hasNew) {
        g_remain = p.getFloat("rem", NAN);
        g_cap    = p.getFloat("cap", NOMINAL_CAPACITY_MAH);
        g_dis    = p.getFloat("dis", 0.0f);
        g_flags  = p.getUInt ("flg", 0);
        g_disp   = p.getInt  ("disp", -1);
    } else {
        // Older firmware's state was counted with the wrong current sign —
        // discard it all (including v4.3's "remMAh") and reseed from OCV.
        p.clear();
        g_remain = NAN;
        g_cap    = NOMINAL_CAPACITY_MAH;
        g_dis    = 0.0f;
        g_flags  = 0;
        g_disp   = -1;
        Serial.println("🔋 Old battery state discarded — reseeding from cell voltage");
    }
    p.end();

    if (!(g_cap > 0.25f * NOMINAL_CAPACITY_MAH && g_cap < 4.0f * NOMINAL_CAPACITY_MAH))
        g_cap = NOMINAL_CAPACITY_MAH;
    if (!(g_dis >= 0.0f && g_dis < 1.0e6f)) g_dis = 0.0f;
    if (!(g_remain >= 0.0f && g_remain <= g_cap)) g_remain = NAN;
    if (g_disp < -1 || g_disp > 100) g_disp = -1;

    float ocvSoC = ocvToSoC(vBoot);

    if (isnan(g_remain)) {
        g_remain = ocvSoC / 100.0f * g_cap;
        g_flags &= ~FL_ANCHORED;
        g_disp   = -1;
        Serial.printf("🔋 No saved state — OCV %.3fV -> %.0f%%\n", vBoot, ocvSoC);
    } else {
        float savedSoC = g_remain / g_cap * 100.0f;
        // Only trust OCV while lightly discharging — charging lifts a
        // LiFePO4 cell's voltage and would read ~99 %.
        bool restingOk = (iBoot > -CHG_THRESHOLD_MA) && (iBoot < RESTING_CURRENT_MA);
        bool mismatch  = fabsf(ocvSoC - savedSoC) > OCV_MISMATCH_THRESHOLD_PERCENT;
        if (restingOk && mismatch) {
            g_remain = ocvSoC / 100.0f * g_cap;
            g_flags &= ~FL_ANCHORED;
            g_disp   = -1;
            Serial.printf("🔋 Saved SoC %.0f%% conflicts with OCV %.0f%% — reseeding from OCV\n",
                          savedSoC, ocvSoC);
        } else {
            Serial.printf("🔋 Restored %.0f/%.0f mAh (%.0f%%) from flash\n",
                          g_remain, g_cap, savedSoC);
        }
    }

    gaugeReady = true;
    updateDisplayPct(g_disp < 0);
    lastSavedDisp = g_disp;
    lastBatSaveMs = millis();
    lastDispMs    = millis();
}

// Start (or restart) the INA219. Safe to call again from loop().
void initBattery() {
    if (!wireStarted) {
        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(400000);
        wireStarted = true;
    }

    if (!inaSetConfig(INA_CFG_SLOW)) {
        // Don't halt — a valve node must keep working without its sensor.
        if (!gaugeReady) Serial.println("⚠️ INA219 not found — battery reporting disabled (bat:-1)");
        inaOk = false;
        return;
    }
    inaOk        = true;
    inaFailCount = 0;
    delay(INA_SLOW_SETTLE_MS);   // first averaged shunt+bus pair

    float v, i;
    if (!inaSample(v, i)) { inaOk = false; return; }

    lastCurrent_mA  = i;
    lastBatteryV    = v;
    ibFiltered_mA   = i;
    lastBatSampleMs = millis();
    lastHealthMs    = millis();

    if (!gaugeReady) gaugeRestore(v, i);
    Serial.printf("🔋 INA219 OK — V:%.3fV I:%+.1fmA (shunt %.3f ohm, cell on VIN%s)\n",
                  v, -i, R_SHUNT_OHM, CELL_ON_VIN_PLUS ? "+" : "-");
}

// Called every loop() pass — non-blocking except the rare INA219 retry.
void batteryService() {
    unsigned long now = millis();

    if (!inaOk) {
        if (now - lastRetryMs >= INA_RETRY_MS) {
            lastRetryMs = now;
            initBattery();
        }
        return;
    }

    if (now - lastBatSampleMs >= BAT_SAMPLE_MS) {
        updateBattery();
        ibFiltered_mA += IB_FILTER_ALPHA * (lastCurrent_mA - ibFiltered_mA);
    }

    if (now - lastDispMs >= DISP_UPDATE_MS) {
        lastDispMs = now;
        updateDisplayPct(false);
    }

    // Config register lost (brown-out / glitch)? Rewrite it.
    if (now - lastHealthMs >= INA_HEALTH_MS) {
        lastHealthMs = now;
        uint16_t c = 0;
        if (inaRead(INA_REG_CONFIG, c) && c != inaCfgNow) {
            Serial.printf("⚠️ INA219 config was 0x%04X — rewriting 0x%04X\n", c, inaCfgNow);
            inaSetConfig(inaCfgNow);
        }
    }

    maybeSaveBattery();

    if (now - lastBatPrintMs >= BAT_PRINT_MS) {
        lastBatPrintMs = now;
        static const char* csName[] = { "DISCHARGING", "CHARGING", "FULL", "IDLE" };
        Serial.printf("🔋 V:%.3fV I:%+.1fmA Rem:%.0f/%.0fmAh SoC:%d%%%s (raw %.1f%%) %s\n",
                      lastBatteryV, -ibFiltered_mA, g_remain, g_cap, g_disp,
                      (g_flags & FL_ANCHORED) ? "" : "~", batterySoCRaw(),
                      csName[chargeState()]);
#if INA_DEBUG
        uint16_t c = 0;
        inaRead(INA_REG_CONFIG, c);
        Serial.printf("   INA raw: shunt %d (%+.2f mV) bus 0x%04X (%.3f V) cfg 0x%04X\n",
                      lastShuntRaw, lastShuntRaw * 0.01f, lastBusRaw,
                      (lastBusRaw >> 3) * 0.004f, c);
#endif
    }
}

// =============================================================================


// =============================================================================
// AgriInverse Mesh Node v1.0 — parent-based routing, source-routed commands
// Board: ESP32 + SX1278 433 MHz. TB6612 PWMA/PWMB/STBY hardwired to 3.3V.
// =============================================================================

#define BROADCAST_ID     0xD1
#define MAX_HOPS         8
#define NEIGHBOR_COUNT   24
#define TX_QUEUE_COUNT   8
#define SEEN_COUNT       32
#define NEIGHBOR_TTL_MS  35000UL
#define LINK_ACK_MS      900UL
#define LINK_RETRIES     3
#define ROUTE_ADV_MS     10000UL
#define ROUTE_TTL        8
#define PULSE_TAIL_MS    60UL

struct Neighbor {
    bool used;
    uint8_t id;
    uint8_t cost;
    int rssi;
    uint32_t lastSeen;
};
Neighbor neighbors[NEIGHBOR_COUNT] = {};

struct TxItem {
    uint8_t dest;
    uint16_t len;
    uint32_t packetId;
    bool reliable;
    char payload[256];
};
TxItem txQueue[TX_QUEUE_COUNT] = {};
uint8_t txHead = 0, txTail = 0, txCount = 0;
TxItem pendingTx = {};
bool pendingActive = false;
uint8_t pendingRetries = 0;
uint32_t pendingSentAt = 0;

struct SeenItem { uint32_t id; uint32_t at; bool used; };
SeenItem seen[SEEN_COUNT] = {};
uint8_t seenCursor = 0;

uint8_t primaryParent = 0;
uint8_t backupParent = 0;
uint8_t routeCost = 255;
uint8_t rankCeiling = 255; // last valid rank; never relax upward (loop prevention)
uint32_t routeSeq = 0;
uint32_t nodeBootId = 0;
uint32_t neighborAdvSeq[256] = {};
uint32_t neighborBootId[256] = {};
uint32_t lastRouteAdv = 0;
uint32_t nextRouteAdvAt = 0;
uint32_t lastParentChange = 0;
uint32_t packetCounter = 1;

// Persistent valve state and transaction journal.
Preferences meshPrefs;
uint32_t lastTxnId = 0;
uint32_t recentTxnIds[8] = {};
uint8_t recentTxnIndex = 0;
bool txnActive = false;
String lastTxnStatus = "";

// Non-blocking valve operation state machine.
enum ValvePhase : uint8_t { VP_IDLE, VP_SAFE, VP_PULSE, VP_TAIL };
struct ValveOperation {
    ValvePhase phase = VP_IDLE;
    uint8_t inPos = 0, inNeg = 0;
    bool opening = false;
    char valve = 'A';
    uint32_t msgId = 0;
    uint32_t phaseAt = 0;
    uint8_t returnPath[MAX_HOPS + 1] = {};
    uint8_t returnLen = 0;
    String fid;
    String bid;
};
ValveOperation valveOp;

String nodeName() { return String("DId") + String(MY_VID); }
uint32_t newPacketId() {
    uint32_t v = esp_random();
    if (!v) v = ++packetCounter;
    return v;
}

bool seenBefore(uint32_t id) {
    uint32_t now = millis();
    for (auto &s : seen) if (s.used && s.id == id && now - s.at < 60000UL) return true;
    return false;
}
void markSeen(uint32_t id) {
    seen[seenCursor] = {id, millis(), true};
    seenCursor = (seenCursor + 1) % SEEN_COUNT;
}

void radioSend(uint8_t dest, const char *payload, size_t len) {
    if (len > 253) { Serial.println("[MESH] TX payload too large"); return; }
    LoRa.idle();
    LoRa.beginPacket();
    LoRa.write(dest);
    LoRa.write((uint8_t)MY_VID);
    LoRa.write((const uint8_t*)payload, len);
    int ok = LoRa.endPacket();
    LoRa.receive();
    if (!ok) Serial.println("[MESH] LoRa TX failed");
}
void radioSend(uint8_t dest, const String &payload) { radioSend(dest, payload.c_str(), payload.length()); }

bool queueTx(uint8_t dest, const String &payload, uint32_t packetId, bool reliable=true) {
    if (payload.length() > 253 || txCount >= TX_QUEUE_COUNT) return false;
    TxItem &q = txQueue[txHead];
    q.dest = dest; q.len = payload.length(); q.packetId = packetId; q.reliable = reliable;
    memcpy(q.payload, payload.c_str(), q.len);
    q.payload[q.len] = 0;
    txHead = (txHead + 1) % TX_QUEUE_COUNT;
    txCount++;
    return true;
}

void sendLinkAck(uint8_t dest, uint32_t packetId) {
    StaticJsonDocument<96> d;
    d["type"] = "link_ack"; d["UId"] = MY_UID; d["ackTo"] = packetId;
    String out; serializeJson(d, out);
    // Never let a blocking LoRa TX extend the latching-valve pulse.
    if (valveOp.phase==VP_PULSE) { queueTx(dest,out,0,false); return; }
    radioSend(dest, out);
    if (pendingActive) pendingSentAt = millis();
}

void serviceTx() {
    if (valveOp.phase==VP_PULSE) return; // preserve the calibrated pulse cutoff
    uint32_t now = millis();
    if (pendingActive && now - pendingSentAt >= LINK_ACK_MS) {
        if (pendingRetries < LINK_RETRIES) {
            pendingRetries++;
            radioSend(pendingTx.dest, pendingTx.payload, pendingTx.len);
            pendingSentAt = now;
            Serial.printf("[MESH] Hop retry %u/%u to %u\n", pendingRetries, LINK_RETRIES, pendingTx.dest);
        } else {
            Serial.printf("[MESH] Hop delivery failed to %u, packet %lu\n", pendingTx.dest, (unsigned long)pendingTx.packetId);
            pendingActive = false;
        }
    }
    if (!pendingActive && txCount) {
        pendingTx = txQueue[txTail];
        txTail = (txTail + 1) % TX_QUEUE_COUNT;
        txCount--;
        radioSend(pendingTx.dest, pendingTx.payload, pendingTx.len);
        if (pendingTx.reliable) {
            pendingActive = true;
            pendingRetries = 0;
            pendingSentAt = millis();
        }
    }
}

int findNeighbor(uint8_t id) {
    for (int i=0;i<NEIGHBOR_COUNT;i++) if (neighbors[i].used && neighbors[i].id==id) return i;
    return -1;
}
void updateNeighbor(uint8_t id, uint8_t cost, int rssi) {
    int ix = findNeighbor(id);
    if (ix < 0) {
        for (int i=0;i<NEIGHBOR_COUNT;i++) if (!neighbors[i].used) { ix=i; break; }
    }
    if (ix < 0) {
        ix=0;
        for (int i=1;i<NEIGHBOR_COUNT;i++) if (neighbors[i].lastSeen < neighbors[ix].lastSeen) ix=i;
    }
    neighbors[ix] = {true,id,cost,rssi,millis()};
}

void chooseParent() {
    uint32_t now = millis();
    int pIx=findNeighbor(primaryParent);
    bool oldAlive=(pIx>=0 && now-neighbors[pIx].lastSeen<=NEIGHBOR_TTL_MS &&
                   neighbors[pIx].cost<rankCeiling);
    int best=-1, second=-1;
    uint16_t bestScore=65535, secondScore=65535;
    for (int i=0;i<NEIGHBOR_COUNT;i++) {
        Neighbor &n=neighbors[i];
        if (!n.used || now-n.lastSeen>NEIGHBOR_TTL_MS || n.cost>=MAX_HOPS) continue;
        if (n.id==MY_VID || n.cost>=rankCeiling) continue; // neighbour must have strictly lower rank
        uint8_t candidateCost=n.cost+1;
        int rssiPenalty=constrain((-n.rssi-45),0,70);
        uint16_t score=(uint16_t)candidateCost*100U+(uint16_t)rssiPenalty;
        if (score<bestScore) { second=best; secondScore=bestScore; best=i; bestScore=score; }
        else if (score<secondScore) { second=i; secondScore=score; }
    }
    if (best>=0) {
        uint8_t newParent=neighbors[best].id;
        uint8_t newCost=neighbors[best].cost+1;
        if (newParent!=primaryParent || newCost!=routeCost) {
            primaryParent=newParent; routeCost=newCost; rankCeiling=min(rankCeiling,newCost); lastParentChange=now;
            Serial.printf("[ROUTE] Primary parent=%u cost=%u RSSI=%d\n",primaryParent,routeCost,neighbors[best].rssi);
            nextRouteAdvAt=millis()+random(100,500);
        }
        backupParent=(second>=0)?neighbors[second].id:0;
    } else if (!oldAlive) {
        primaryParent=0; backupParent=0; routeCost=255;
        Serial.println("[ROUTE] No reachable parent currently");
        nextRouteAdvAt=millis()+random(100,500);
    } else if (second>=0) backupParent=neighbors[second].id;
    else backupParent=0;
}

void sendRouteAdvertisement() {
    StaticJsonDocument<160> d;
    d["type"]="route_adv"; d["UId"]=MY_UID;
    d["originId"]=MY_VID; d["parentId"]=primaryParent;
    d["backupId"]=backupParent; d["cost"]=routeCost;
    d["bootId"]=nodeBootId; d["seq"]=++routeSeq; d["ttl"]=ROUTE_TTL; d["msgId"]=newPacketId();
    String out; serializeJson(d,out);
    radioSend(BROADCAST_ID,out);
    Serial.printf("[ROUTE] Advertised node=%u parent=%u backup=%u cost=%u\n",MY_VID,primaryParent,backupParent,routeCost);
    lastRouteAdv=millis();
    nextRouteAdvAt=millis()+ROUTE_ADV_MS+(uint32_t)random(0,3000);
}

void forwardRouteAdvertisement(JsonDocument &doc, uint8_t src) {
    uint8_t origin=doc["originId"]|0;
    if (origin==MY_VID) return;
    uint8_t ttl=doc["ttl"]|0;
    uint32_t id=doc["msgId"]|0;
    if (!ttl || !primaryParent || src==primaryParent || !id) return;
    if (seenBefore(id)) return;
    markSeen(id);
    doc["ttl"]=(uint8_t)(ttl-1);
    String out; serializeJson(doc,out);
    queueTx(primaryParent,out,id,true);
}

void buildReturnPath(JsonArrayConst path, uint8_t pathLen, uint8_t *out, uint8_t &outLen) {
    outLen=0;
    for (int i=(int)pathLen-2;i>=0 && outLen<MAX_HOPS;i--) out[outLen++]=path[i].as<uint8_t>();
    if (outLen<MAX_HOPS+1) out[outLen++]=GATEWAY_ID;
}

void sendCommandResult(uint32_t replyTo, const String &status, const String &fid,
                       const String &bid, const uint8_t *returnPath, uint8_t returnLen,
                       bool ota=false, const String &detail="") {
    StaticJsonDocument<512> d;
    d["type"]=ota?"ota_ack":"ack"; d["UId"]=MY_UID; d["VId"]=MY_VID;
    d["msgId"]=newPacketId(); d["replyTo"]=replyTo; d["hop"]=MAX_HOPS;
    d["FId"]=fid; d["BId"]=bid; d["from"]=nodeName(); d["status"]=status;
    if (ota) {
        if (detail.length()) d["detail"] = detail;
    } else {
        updateBattery();
        d["bat"]=batteryPct();
        if (inaOk) { d["ib"]=(int)lroundf(-ibFiltered_mA); d["cs"]=(int)chargeState(); d["bv"]=serialized(String(lastBatteryV,2)); }
    }
    JsonArray p=d.createNestedArray("path");
    for (uint8_t i=0;i<returnLen;i++) p.add(returnPath[i]);
    d["pathIndex"]=0;
    String out; serializeJson(d,out);
    if (out.length()>253 && d.containsKey("bv")) { d.remove("bv"); out=""; serializeJson(d,out); }
    if (out.length()>253 && d.containsKey("ib")) { d.remove("ib"); d.remove("cs"); out=""; serializeJson(d,out); }
    if (out.length()>253) { Serial.println("[MESH] Result exceeds LoRa payload; not sent"); return; }
    if (!returnLen) { Serial.println("[MESH] Missing return path; result not sent"); return; }
    queueTx(returnPath[0],out,d["msgId"].as<uint32_t>(),true);
}

// Existing TB6612 valve-state persistence, retained from node v4.5.
void loadValveState() {
    Preferences p;
    p.begin("valve-state", true);
    valveStateA=(ValveState)p.getInt("A",VS_UNKNOWN);
    valveStateB=(ValveState)p.getInt("B",VS_UNKNOWN);
    p.end();
    Serial.printf("[STATE] Loaded A:%d B:%d (last commanded state; no position feedback)\n",valveStateA,valveStateB);
}
void saveValveState(const String &valve, ValveState state) {
    Preferences p; p.begin("valve-state",false); p.putInt(valve.c_str(),(int)state); p.end();
}
bool isRedundant(const String &valve, const String &cmd) {
    ValveState cur=(valve=="A")?valveStateA:valveStateB;
    if (cur==VS_UNKNOWN) return false;
    return (cmd=="open" && cur==VS_OPEN) || (cmd=="close" && cur==VS_CLOSED);
}
void updateState(const String &valve, const String &cmd) {
    ValveState next=(cmd=="open")?VS_OPEN:VS_CLOSED;
    if (valve=="A") valveStateA=next; else valveStateB=next;
    saveValveState(valve,next);
}
void safeStartupPins() {
    pinMode(AIN1,OUTPUT); pinMode(AIN2,OUTPUT);
    pinMode(BIN1,OUTPUT); pinMode(BIN2,OUTPUT);
    digitalWrite(AIN1,LOW); digitalWrite(AIN2,LOW);
    digitalWrite(BIN1,LOW); digitalWrite(BIN2,LOW);
}

bool recentTxnSeen(uint32_t msgId) {
    for (uint8_t i=0;i<8;i++) if (recentTxnIds[i]==msgId && msgId!=0) return true;
    return false;
}
void persistTxn(uint32_t msgId, bool active, const String &status) {
    bool isNew=!recentTxnSeen(msgId);
    if (isNew && msgId) {
        recentTxnIds[recentTxnIndex]=msgId;
        recentTxnIndex=(recentTxnIndex+1)%8;
    }
    meshPrefs.begin("mesh-txn",false);
    meshPrefs.putUInt("lastId",msgId);
    meshPrefs.putBool("active",active);
    meshPrefs.putString("status",status);
    meshPrefs.putUChar("ri",recentTxnIndex);
    for (uint8_t i=0;i<8;i++) { char key[4]; snprintf(key,sizeof(key),"r%u",i); meshPrefs.putUInt(key,recentTxnIds[i]); }
    meshPrefs.end();
    lastTxnId=msgId; txnActive=active; lastTxnStatus=status;
}

void startValveOperation(char valve, const String &cmd, uint32_t msgId,
                         const String &fid, const String &bid,
                         const uint8_t *returnPath, uint8_t returnLen) {
    if (valveOp.phase!=VP_IDLE) return;
    if (valve=='A') { valveOp.inPos=AIN1; valveOp.inNeg=AIN2; }
    else            { valveOp.inPos=BIN1; valveOp.inNeg=BIN2; }
    valveOp.valve=valve; valveOp.opening=(cmd=="open"); valveOp.msgId=msgId;
    valveOp.fid=fid; valveOp.bid=bid; valveOp.returnLen=returnLen;
    memcpy(valveOp.returnPath,returnPath,returnLen);
    digitalWrite(valveOp.inPos,LOW); digitalWrite(valveOp.inNeg,LOW);
    persistTxn(msgId,true,"IN_PROGRESS");
    valveOp.phase=VP_SAFE; valveOp.phaseAt=millis();
    updateBattery(); inaUseFast();
    Serial.printf("[VALVE] V%u %c %s — starting pulse\n",MY_VID,valve,valveOp.opening?"OPEN":"CLOSE");
}

void serviceValveOperation() {
    if (valveOp.phase==VP_IDLE) return;
    uint32_t now=millis();
    if (valveOp.phase==VP_SAFE && now-valveOp.phaseAt>=SAFE_MS) {
        digitalWrite(valveOp.inPos,valveOp.opening?HIGH:LOW);
        digitalWrite(valveOp.inNeg,valveOp.opening?LOW:HIGH);
        valveOp.phase=VP_PULSE; valveOp.phaseAt=now;
    } else if (valveOp.phase==VP_PULSE && now-valveOp.phaseAt>=PULSE_MS) {
        digitalWrite(valveOp.inPos,LOW); digitalWrite(valveOp.inNeg,LOW);
        valveOp.phase=VP_TAIL; valveOp.phaseAt=now;
    } else if (valveOp.phase==VP_TAIL && now-valveOp.phaseAt>=PULSE_TAIL_MS) {
        updateBattery(); inaUseSlow();
        String action=valveOp.opening?"open":"close";
        updateState(String(valveOp.valve),action);
        String status=String("Valve ")+valveOp.valve+(valveOp.opening?" OPEN_PULSE_COMPLETED":" CLOSE_PULSE_COMPLETED");
        persistTxn(valveOp.msgId,false,status);
        sendCommandResult(valveOp.msgId,status,valveOp.fid,valveOp.bid,valveOp.returnPath,valveOp.returnLen,false);
        Serial.printf("[VALVE] V%u %c pulse completed; physical position is not sensed\n",MY_VID,valveOp.valve);
        valveOp.phase=VP_IDLE;
    }
}

void handleRoutedPacket(uint8_t dest, uint8_t src, char *buf, uint16_t len, int rssi) {
    StaticJsonDocument<600> d;
    if (deserializeJson(d,buf,len)!=DeserializationError::Ok) return;
    const char *type=d["type"]|"";
    if (strcmp(d["UId"]|"",MY_UID)!=0) return;

    uint32_t packetId=d["msgId"]|0;
    if (dest==MY_VID && strcmp(type,"link_ack")!=0 && packetId) sendLinkAck(src,packetId);

    if (strcmp(type,"link_ack")==0) {
        uint32_t ackTo=d["ackTo"]|0;
        if (pendingActive && pendingTx.packetId==ackTo) { pendingActive=false; pendingRetries=0; }
        return;
    }

    if (strcmp(type,"beacon")==0) {
        updateNeighbor(GATEWAY_ID,0,rssi);
        chooseParent();
        return;
    }

    if (strcmp(type,"route_adv")==0) {
        uint8_t origin=d["originId"]|0;
        uint8_t p=d["parentId"]|0;
        uint8_t cost=d["cost"]|255;
        if (dest==BROADCAST_ID && src==origin && origin!=MY_VID && cost<255) {
            uint32_t seq=d["seq"]|0;
            uint32_t boot=d["bootId"]|0;
            if (seq && (neighborBootId[origin]!=boot || !neighborAdvSeq[origin] ||
                        (int32_t)(seq-neighborAdvSeq[origin])>0)) {
                neighborBootId[origin]=boot;
                neighborAdvSeq[origin]=seq;
                updateNeighbor(origin,cost,rssi);
            }
        }
        chooseParent();
        forwardRouteAdvertisement(d,src);
        return;
    }

    if (strcmp(type,"ack")==0 || strcmp(type,"ota_ack")==0) {
        JsonArrayConst path=d["path"].as<JsonArrayConst>();
        uint8_t pathLen=path.size();
        uint8_t idx=d["pathIndex"]|0;
        if (idx>=pathLen || path[idx].as<uint8_t>()!=MY_VID) return;
        if (idx+1<pathLen) {
            d["pathIndex"]=(uint8_t)(idx+1);
            String out; serializeJson(d,out);
            queueTx(path[idx+1].as<uint8_t>(),out,packetId,true);
        }
        return;
    }

    if (strcmp(type,"command_broadcast")!=0 && strcmp(type,"ota")!=0) return;
    int target=d["VId"]|-1;
    JsonArrayConst path=d["path"].as<JsonArrayConst>();
    uint8_t pathLen=path.size();
    uint8_t idx=d["pathIndex"]|0;
    if (target<1 || target>15 || pathLen==0 || pathLen>MAX_HOPS || idx>=pathLen || path[idx].as<uint8_t>()!=MY_VID) return;

    if (idx+1<pathLen) {
        d["pathIndex"]=(uint8_t)(idx+1);
        String out; serializeJson(d,out);
        uint8_t next=path[idx+1].as<uint8_t>();
        if (!queueTx(next,out,packetId,true)) Serial.println("[MESH] Forward queue full");
        return;
    }

    uint8_t returnPath[MAX_HOPS+1]; uint8_t returnLen=0;
    buildReturnPath(path,pathLen,returnPath,returnLen);
    String fid=d["FId"]|MY_FID, bid=d["BId"]|MY_BID;
    if (strcmp(type,"ota")==0) {
        // OTA is executed only by the addressed node after the routed packet
        // reaches the final hop. The gateway supplies Wi-Fi credentials and
        // the HTTPS firmware URL in the existing OTA/mode payload.
        const char *ssid = d["wifi"] | "";
        const char *pass = d["pass"] | "";
        const char *url  = d["url"]  | "";
        if (!strlen(ssid) || !strlen(url)) {
            sendCommandResult(packetId,"fail",fid,bid,returnPath,returnLen,true,
                              "missing WiFi SSID or firmware URL");
            return;
        }
        if ((d.containsKey("FId") && fid != MY_FID) ||
            (d.containsKey("BId") && bid != MY_BID)) {
            sendCommandResult(packetId,"fail",MY_FID,MY_BID,returnPath,returnLen,true,
                              "farm/block identity mismatch");
            return;
        }

        Serial.printf("[OTA] V%u: starting WiFi OTA from %s\n",MY_VID,url);
        WiFi.mode(WIFI_STA);
        WiFi.begin(ssid,pass);
        uint32_t wifiDeadline=millis()+25000UL;
        while (WiFi.status()!=WL_CONNECTED && (int32_t)(millis()-wifiDeadline)<0) delay(250);
        if (WiFi.status()!=WL_CONNECTED) {
            WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
            sendCommandResult(packetId,"fail",MY_FID,MY_BID,returnPath,returnLen,true,
                              "WiFi connection failed");
            return;
        }

        WiFiClientSecure otaClient;
        otaClient.setInsecure(); // Matches the existing v4.5 OTA trust model.
        otaClient.setTimeout(20000);
        httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
        httpUpdate.rebootOnUpdate(false); // Send OTA ACK before rebooting.
        t_httpUpdate_return otaResult=httpUpdate.update(otaClient,url);
        if (otaResult==HTTP_UPDATE_OK) {
            WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
            sendCommandResult(packetId,"ok",MY_FID,MY_BID,returnPath,returnLen,true,
                              "firmware written; rebooting");
            Serial.println("[OTA] Firmware written; ACK queued, rebooting in 1.5 s");
            delay(1500);
            ESP.restart();
        }

        String otaError = (otaResult==HTTP_UPDATE_NO_UPDATES)
            ? String("no update available") : httpUpdate.getLastErrorString();
        WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
        sendCommandResult(packetId,"fail",MY_FID,MY_BID,returnPath,returnLen,true,
                          otaError.length()?otaError:String("HTTP update failed"));
        Serial.printf("[OTA] Failed: %s\n",otaError.c_str());
        return;
    }

    String valve=d["valve"]|""; valve.toUpperCase();
    String cmd=d["command"]|""; cmd.toLowerCase();
    if ((valve!="A" && valve!="B") || (cmd!="open" && cmd!="close")) {
        sendCommandResult(packetId,"rejected — invalid valve or command",fid,bid,returnPath,returnLen,false);
        return;
    }
    if (fid.length() && fid!=MY_FID) { sendCommandResult(packetId,"rejected — FId mismatch",MY_FID,MY_BID,returnPath,returnLen,false); return; }
    if (bid.length() && bid!=MY_BID) { sendCommandResult(packetId,"rejected — BId mismatch",MY_FID,MY_BID,returnPath,returnLen,false); return; }

    if (packetId==lastTxnId) {
        if (!txnActive) sendCommandResult(packetId,lastTxnStatus,MY_FID,MY_BID,returnPath,returnLen,false);
        return;
    }
    if (recentTxnSeen(packetId)) {
        sendCommandResult(packetId,"duplicate — previously processed; no new pulse",MY_FID,MY_BID,returnPath,returnLen,false);
        return;
    }
    if (valveOp.phase!=VP_IDLE) return;
    if (isRedundant(valve,cmd)) {
        persistTxn(packetId,false,String("Valve ")+valve+(cmd=="open"?" already open":" already closed"));
        sendCommandResult(packetId,lastTxnStatus,MY_FID,MY_BID,returnPath,returnLen,false);
        return;
    }
    startValveOperation(valve[0],cmd,packetId,MY_FID,MY_BID,returnPath,returnLen);
}

void setup() {
    safeStartupPins();
    Serial.begin(115200);
    delay(200);
    Serial.printf("\n[BOOT] AgriInverse Mesh Node v1.0 | Node ID=%u\n",MY_VID);
    loadValveState();
    meshPrefs.begin("mesh-txn",true);
    lastTxnId=meshPrefs.getUInt("lastId",0);
    txnActive=meshPrefs.getBool("active",false);
    lastTxnStatus=meshPrefs.getString("status","");
    recentTxnIndex=meshPrefs.getUChar("ri",0)%8;
    for (uint8_t i=0;i<8;i++) { char key[4]; snprintf(key,sizeof(key),"r%u",i); recentTxnIds[i]=meshPrefs.getUInt(key,0); }
    meshPrefs.end();
    if (txnActive) {
        persistTxn(lastTxnId,false,"UNCERTAIN_AFTER_RESET");
        Serial.println("[SAFETY] Previous pulse interrupted by reset; will not repeat automatically");
    }
    initBattery();
    randomSeed(esp_random());
    nodeBootId=esp_random(); if (!nodeBootId) nodeBootId=1;
    nextRouteAdvAt=millis()+(uint32_t)random(1000,8000);
    SPI.begin();
    LoRa.setPins(LORA_SS,LORA_RST,LORA_DIO0);
    if (!LoRa.begin(LORA_FREQ)) { Serial.println("[FATAL] SX1278 init failed"); while(true) delay(1000); }
    LoRa.setSpreadingFactor(7); LoRa.setSignalBandwidth(125E3); LoRa.setCodingRate4(5);
    LoRa.setSyncWord(0xAB); LoRa.setPreambleLength(8); LoRa.enableCrc(); LoRa.setTxPower(17);
    LoRa.receive();
    Serial.println("[MESH] Radio RX continuous; waiting for gateway beacon");
}

void loop() {
    int packetSize=LoRa.parsePacket();
    if (packetSize>=2) {
        uint8_t dest=LoRa.read(); uint8_t src=LoRa.read();
        char buf[256]; uint16_t n=0;
        while (LoRa.available() && n<sizeof(buf)-1) buf[n++]=(char)LoRa.read();
        buf[n]=0; int rssi=LoRa.packetRssi();
        if (dest==MY_VID || dest==BROADCAST_ID) handleRoutedPacket(dest,src,buf,n,rssi);
        LoRa.receive();
    }
    chooseParent();
    if (primaryParent && valveOp.phase!=VP_PULSE && !pendingActive && txCount==0 && (int32_t)(millis()-nextRouteAdvAt)>=0) sendRouteAdvertisement();
    serviceValveOperation();
    if (valveOp.phase==VP_PULSE && inaOk && millis()-lastBatSampleMs>=PULSE_SAMPLE_MS)
        updateBattery(); // retain fast INA219 pulse sampling without blocking radio RX
    serviceTx();
    batteryService();
    delay(2);
}
