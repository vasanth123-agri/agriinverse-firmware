// =============================================================================
//  AgriInverse — ESP32 LoRa/LTE Gateway  v8.1
//  (hybrid unicast mesh + listen-before-talk)
//
//  Works with valve node v4.7 (same file set). NOT compiled/tested on hardware.
//
//  v8.1 FIXES
//   1. No more reboots: AgriLoRaRadio.h (v2 of RadioHeadCompat) polls the SX1278 from loraTask
//      only. RadioHead's DIO0 interrupt (SPI inside an ISR, on another core
//      than loraTask) is gone. Keep AgriLoRaRadio.h next to this file.
//   2. Motor node works again: it runs Arduino-LoRa, so packets to 0xD2 / 0xD1
//      are sent WITHOUT RadioHead's 4-byte header, and its replies (no header)
//      are accepted. Valve nodes still get the RadioHead header as before.
//   3. First-hop link-ACK timer starts when the packet actually leaves the
//      radio (listen-before-talk can hold it up to 1.5 s), so a busy channel no
//      longer causes false "first hop dead" route switches.
//   4. Mesh TX queue 4 -> 8 (link-ACKs were dropped when it filled).
//   5. Diagnostics: LoRa TX failures and CRC errors.
//   6. MQTT QoS 1 (AWS IoT supports QoS 0 and 1) + duplicate-delivery filter.
//   7. MQTT stability: keepalive 60 s, modem MQTT service re-initialised after
//      a modem restart, data link re-checked on failed reconnects, link
//      checked every 2 s (2 misses = drop) instead of every 10 ms.
//
//  ADDRESSING: every LoRa packet is [dest][src][JSON] and dest is always ONE
//  address — valve 1..15 or gateway 0xBB. Nothing is broadcast to the valves.
//  (Only motor OTA still uses 0xD1, because the motor firmware is unchanged.)
//
//  ROUTE ESCALATION PER COMMAND (one job at a time, same msgId every attempt)
//    0. dynamic route (learned from valve route adverts)  <- HYBRID
//    1. static path 1, 2, 3  (STATIC_ROUTES table, SECTION 9b — EDIT IT)
//    2. direct [VId]         (used when a node has no static row)
//    3. same route again     (plain retry, covers a lost packet)
//  If the first hop does not link-ack, the gateway switches to the next route
//  immediately. After MESH_ATTEMPTS attempts a no_ack is published.
//
//  MULTI-TARGET:  MQTT "device/cmd" may carry  "VIds":[1,3,7]  instead of "VId".
//  It is split into one independent routed job per valve; each publishes its
//  own relay_ack or no_ack.
//
//  COLLISION AVOIDANCE: listen-before-talk on every gateway TX (non-blocking,
//  RSSI based); one transaction at a time.
//
//  MQTT/AWS message formats are unchanged (relay_ack, no_ack, ota_ack,
//  ota_no_ack, power).
//
//  Required library: TinyGSM fork with A7670 MQTT support. Set the APN in SECTION 3.
//
//  OLED LAYOUT (128×64, SSD1306):
//  ┌──────────────────────────────┐
//  │ LoRa [▂▄▆█]    GSM [▂▄▆█]    │
//  │ LORA:OK  MQTT:OK             │
//  │ CMD:V7 A open                │
//  │ V7 TRY 2/4 14s +2            │
//  │ ERR:--           -82dBm      │
//  └──────────────────────────────┘
// =============================================================================

#define TINY_GSM_MODEM_A7670
#define SerialMon  Serial
#define SerialAT   Serial1
#define TINY_GSM_DEBUG SerialMon
#define GSM_PIN    ""

#include <TinyGsmClient.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include "RadioHeadCompat.h"     // v2 polling driver (replaces RadioHeadCompat.h), no interrupts
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>               // gateway self-OTA only
#include <WiFiClientSecure.h>
#include <HTTPUpdate.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "certificate.h"
#include "privatekey.h"
#include "root_ca.h"

// =============================================================================
//  SECTION 1 — IDENTITY & PINS
// =============================================================================

#define DEVICE_ID    "66"

#define MODEM_RX     16
#define MODEM_TX     17
#define MODEM_PWKEY  4

#define LORA_SS      5
#define LORA_RST     14
#define LORA_DIO0    26
#define LORA_FREQ    433E6

RadioHeadCompat LoRa(LORA_SS, LORA_DIO0);

#define NODE3_ID     0xBB   // this gateway
#define NODE6_ID     0xD2   // Motor relay node
#define MOTOR_USES_RADIOHEAD 0   // 0 = motor firmware uses Arduino-LoRa (LoRa.h)

// =============================================================================
//  SECTION 2 — OLED
// =============================================================================

#define OLED_SDA     21
#define OLED_SCL     22
#define OLED_ADDR    0x3C
#define SCREEN_W     128
#define SCREEN_H     64
#define OLED_RESET   -1

Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, OLED_RESET);
static bool oledOK = false;

// =============================================================================
//  SECTION 3 — LTE NETWORK & BROKER
// =============================================================================

const char apn[]      = "iot.com";
const char gprsUser[] = "";
const char gprsPass[] = "";

const char broker[]            = "a2nvakoqnh614u-ats.iot.us-east-1.amazonaws.com";
const int  broker_port         = 8883;
const char client_id[]         = DEVICE_ID;

const char subscribe_topic[]     = "device/cmd";
const char ota_subscribe_topic[] = "OTA/mode";
const char publish_topic[]       = "relay/ack";
const char publish_power_topic[] = "relay/power";
const char publish_ota_topic[]   = "relay/ota_ack";

#define LTE_WATCHDOG_MS     (10UL * 60 * 1000)
#define MQTT_QOS            1        // AWS IoT: 0 or 1 (2 is not supported)
#define MQTT_KEEPALIVE_S    60       // carrier NATs drop idle TCP after a few minutes
#define MQTT_LINK_CHECK_MS  2000UL   // how often to ask the modem if MQTT is up
// PERSISTENT SESSION: so AWS keeps QoS 1 commands sent while the gateway is
// offline, the CONNECT must use clean_session = 0. The TinyGSM fork builds the
// AT+CMQTTCONNECT command itself — see the note in mqttConnectOnce().

// =============================================================================
//  SECTION 4 — LoRa RF + MESH PARAMETERS  (must match valve node v4.7)
// =============================================================================

#define LORA_SF        7
#define LORA_BW        125E3
#define LORA_CR        5
#define LORA_SYNCWORD  0xAB
#define LORA_TXPOWER   20
#define LORA_PREAMBLE  8
#define LORA_MAX_BODY  249
#define RELAY_HEADROOM 16

#define BROADCAST_ID    0xD1     // MOTOR OTA ONLY (motor firmware unchanged). Valve traffic is always unicast
#define MAX_VALVES      15
#define MOTOR_MESH_VID  0

// Hop budget put in every routed command (same field as before).
#define MESH_HOP_COUNT  15

#define MESH_ATTEMPTS        3       // route attempts per command
#define NODE_WORK_MS         900     // safe delay + pulse + tail + battery read
#define MESH_MARGIN_MS       1500
#define MESH_MIN_TIMEOUT_MS  12000
#define MESH_GUARD_MS        1500    // quiet time between jobs

// ---- Routing switches ----
#define USE_DYNAMIC_ROUTES   1       // hybrid: learned routes first, then static, then direct
#define BEACON_MS            5000UL  // one unicast beacon per period, rotating over valves 1..15
#define MOTOR_OTA_TIMEOUT_MS 13000UL // motor OTA is fire-and-wait on a fixed address
#define HOP_BUDGET_MS        1200    // per-hop time budget for routed packets
#define HOP_FAIL_RECOVERY_MS 4000    // mid-path hop retries by a node
#define HOP_ACK_MS           1200    // wait for first-hop link-ACK after the packet left the radio

// ---- Listen-before-talk (gateway TX) ----
#define CH_BUSY_RSSI_DBM     -100    // RSSI above this = channel busy (tune to your noise floor)
#define LBT_MAX_WAIT_MS      1500

// =============================================================================
//  SECTION 5 — QUEUE DEPTHS & TIMEOUTS
// =============================================================================

#define RX_QUEUE_DEPTH       16
#define TX_HI_QUEUE_DEPTH    8
#define TX_LO_QUEUE_DEPTH    16
#define MESH_TX_QUEUE_DEPTH  8
#define MESH_JOB_QUEUE_DEPTH 24
#define MQTT_PUB_QUEUE_DEPTH 8

#define MQTT_RETRY_MIN_MS   10000UL
#define MQTT_RETRY_MAX_MS   60000UL
#define LORA_WATCHDOG_MS    (5UL * 60 * 1000)

#define CMD_MAX_RETRIES  2          // motor (fixed address)
#define CMD_RETRY_MS     90000UL
#define MAX_MQTT_FAILURES  5

// =============================================================================
//  SECTION 6 — ERROR CODES
// =============================================================================

#define ERR_NONE          0
#define ERR_NO_ACK      100
#define ERR_LORA_REINIT 101
#define ERR_INVALID_PKT 102
#define ERR_JSON_PARSE  103

// =============================================================================
//  SECTION 7 — STRUCTS
// =============================================================================

struct LoRaRxPacket {
    uint8_t  src;
    uint8_t  dest;
    uint8_t  buf[256];
    uint16_t len;
    int      rssi;
    float    snr;
};

struct LoRaTxPacket {
    uint8_t  dest;
    uint8_t  src;
    uint8_t  buf[256];
    uint16_t len;
};

struct MqttPubReq {
    char topic[64];
    char payload[384];
};

struct PendingCmd {
    bool     active      = false;
    uint8_t  destNode    = 0;
    uint8_t  retryCount  = 0;
    uint32_t nextRetryMs = 0;
    char     payload[256]= {};
    uint16_t payloadLen  = 0;
    char     deviceId[32]= {};
    char     actuator[16]= {};
    char     ackJson[384]= {};
};

enum MeshKind : uint8_t { MK_CMD = 0, MK_OTA = 1 };
struct MeshJob {
    uint8_t  kind;
    uint8_t  vId;            // 1..15, or 0 with motorMesh for motor OTA
    bool     motorMesh;
    uint32_t msgId;
    char     deviceId[32];
    char     valve[4];
    char     cmd[8];
    char     nodeType[24];
    uint16_t payloadLen;
    char     payload[256];
};

struct JobKey {
    bool     used;
    uint8_t  kind;
    uint8_t  vId;
    bool     motorMesh;
    char     valve[4];
    char     cmd[8];
};

struct MeshTxn {
    bool     active   = false;
    MeshJob  job;
    uint8_t  attempt  = 0;
    uint32_t deadline = 0;
    bool     hopAcked = false;
    uint8_t  hopRetries = 0;
    uint32_t hopAckDeadline = 0;
    uint8_t  option   = 0;               // next route option to try
    uint8_t  lastPath[15] = {};
    uint8_t  lastLen  = 0;
    LoRaTxPacket lastPkt;                // exact bytes last sent
};

struct SelfOtaJob {
    char deviceType[24] = {};
    char uid[32]        = {};
    char ssid[64]       = {};
    char pass[64]       = {};
    char url[220]       = {};
};

// =============================================================================
//  SECTION 8 — DISPLAY STATE
// =============================================================================

struct DisplayState {
    bool     loraActive   = false;
    bool     mqttOnline   = false;
    int      loraRSSI     = -120;
    int      gsmRSSI      = 0;
    uint16_t errorCode    = ERR_NONE;
    char     lastCmd[32]  = "--";
};
static volatile DisplayState dState;

// =============================================================================
//  SECTION 9 — RTOS OBJECTS & MESH STATE
// =============================================================================

static QueueHandle_t  rxQueue;
static QueueHandle_t  txHiQueue;
static QueueHandle_t  txLoQueue;
static QueueHandle_t  meshTxQueue;
static QueueHandle_t  meshJobQueue;
static QueueHandle_t  mqttPubQueue;
static QueueHandle_t  otaJobQueue;

static TaskHandle_t   loraTaskHandle    = nullptr;
static TaskHandle_t   mqttTaskHandle    = nullptr;
static TaskHandle_t   appTaskHandle     = nullptr;
static TaskHandle_t   displayTaskHandle = nullptr;
static TaskHandle_t   otaTaskHandle     = nullptr;

#define PENDING_MOTOR_IDX  1
static PendingCmd pendingCmd[2];

static MeshTxn  meshTxn;

static uint8_t  meshParent[256] = {};
static uint8_t  meshBackupParent[256] = {};
static uint8_t  meshCost[256] = {};
static uint32_t meshRouteSeq[256] = {};
static uint32_t meshRouteBoot[256] = {};
static uint32_t meshRouteSeen[256] = {};
static uint32_t gatewayBeaconSeq = 0;
static uint32_t lastGatewayBeacon = 0;
#define ROUTE_STALE_MS 60000UL
#define ROUTE_MAX_HOPS 15
static volatile bool meshBusy = false;   // gates fixed-address LoRa TX
static volatile uint32_t meshTxDoneMs = 0;  // when the last meshTxQueue packet left the radio
static uint32_t meshNextFree  = 0;

// =============================================================================
//  SECTION 9b — STATIC ROUTE TABLE   *** EDIT FOR YOUR REAL TOPOLOGY ***
//
//  STATIC_ROUTES[vId][alt] = { hopCount, { firstHop, ..., vId } }
//  The gateway is implicit at the start. The LAST entry must be the target.
//  Up to 3 alternatives per node, tried in order after the dynamic route.
//  Unlisted entries (len 0) are skipped. Make alternatives node-disjoint
//  where possible so one dead node cannot break all of them.
//
//  EXAMPLE below (replace!):  V1, V2 hear the gateway directly.
//    V3 is behind V2 (alt: behind V1);  V4 is behind V3.
// =============================================================================

#define MAX_STATIC_ALTS 3
struct StaticRoute { uint8_t len; uint8_t hop[ROUTE_MAX_HOPS]; };

static const StaticRoute STATIC_ROUTES[MAX_VALVES + 1][MAX_STATIC_ALTS] = {
  /* 0 */ { {0,{0}}, {0,{0}}, {0,{0}} },
  /* 1 */ { {1,{1}},        {2,{2,1}},     {0,{0}} },
  /* 2 */ { {1,{2}},        {2,{1,2}},     {0,{0}} },
  /* 3 */ { {2,{2,3}},      {2,{1,3}},     {3,{1,2,3}} },
  /* 4 */ { {3,{2,3,4}},    {3,{1,3,4}},   {0,{0}} },
  // 5..15: add your own rows; missing rows are zero-filled (= no static route)
};

// =============================================================================
//  SECTION 10 — SHARED STATE
// =============================================================================

static volatile bool     mqttOnline   = false;
static volatile uint32_t lastLoRaRxMs = 0;

#define RETRY_RESULT_SHOW_MS 10000UL
static char     retryResult[22]  = "";
static uint32_t retryResultUntil = 0;

// =============================================================================
//  SECTION 11 — DIAGNOSTICS
// =============================================================================

struct Diag {
    uint32_t rxTotal;
    uint32_t rxDroppedDest;
    uint32_t rxDroppedJson;
    uint32_t txSent;
    uint32_t txQueueFull;
    uint32_t mqttPubOk;
    uint32_t mqttPubFail;
    uint32_t mqttReconnects;
    uint32_t lteWatchdogFires;
    uint32_t radioReinits;
    uint32_t cmdRetries;
    uint32_t cmdAckAttempt1;
    uint32_t cmdAckAttempt2;
    uint32_t cmdAckAttempt3;
    uint32_t cmdNoAck;
    uint32_t meshJobsDropped;
    uint32_t meshRepeatsIgnored;
    uint32_t lbtDeferrals;
    uint32_t txFailed;
};
static Diag diag = {};

// =============================================================================
//  SECTION 12 — MODEM
// =============================================================================

TinyGsm modem(SerialAT);

// =============================================================================
//  SECTION 13 — FORWARD DECLARATIONS
// =============================================================================

void  loraTask(void*);
void  mqttTask(void*);
void  appTask(void*);
void  displayTask(void*);
void  otaTask(void*);
void  reinitLoRaRadio();
bool  enqueueTxHi(uint8_t dest, uint8_t src, const uint8_t* data, uint16_t len);
bool  enqueueTxLo(uint8_t dest, uint8_t src, const uint8_t* data, uint16_t len);
bool  enqueueTxHiJson(uint8_t dest, uint8_t src, JsonDocument& doc);
void  processRxPacket(LoRaRxPacket& pkt);
void  handleLoRaAck(DynamicJsonDocument& loraDoc, uint8_t srcNode);
void  handleMeshAck(DynamicJsonDocument& loraDoc, uint8_t srcNode);
void  handleLoRaPower(DynamicJsonDocument& doc);
void  mqttCallback(const char* topic, const uint8_t* payload, uint32_t len);
bool  mqttConnectOnce();
void  enqueueValveCommand(uint8_t vId, const String& device, const String& valve,
                          const String& cmd, const String& fid, const String& bid);
void  enqueueMotorCommand(const String& device, const String& state,
                          const String& fid, const String& bid);
void  enqueueMqttStatus(bool connected);
void  armRetry(int idx, uint8_t dest, const char* device,
               const char* actuator, const char* jsonBuf, uint16_t len);
void  publishAck(int idx);
void  publishNoAck(int idx);
void  clearPending(int idx);
void  meshTick();
void  setError(uint16_t code);
void  clearError();
void  setRetryResult(const char* text);
void  printDiagnostics();
int   parseVId(DynamicJsonDocument& doc);
void  handleOtaCommand(DynamicJsonDocument& doc);
void  publishOtaAck(bool success, const char* deviceId, const char* nodeType, const char* detail);
void  oledRender();

// =============================================================================
//  SECTION 14 — HELPERS
// =============================================================================

void setError(uint16_t code) {
    dState.errorCode = code;
    Serial.printf("⚠️ Error set: %d\n", code);
}

void clearError() {
    dState.errorCode = ERR_NONE;
}

void setRetryResult(const char* text) {
    strlcpy(retryResult, text, sizeof(retryResult));
    retryResultUntil = millis() + RETRY_RESULT_SHOW_MS;
}

uint32_t newMsgId() {
    uint32_t v;
    do { v = esp_random() & 0x7FFFFFFFUL; } while (v == 0);
    return v;
}

int parseVId(DynamicJsonDocument& doc) {
    if (!doc.containsKey("VId")) return -1;
    JsonVariantConst v = doc["VId"];
    if (v.is<int>()) return v.as<int>();
    if (v.is<const char*>()) {
        const char* s = v.as<const char*>();
        if (!s || !strlen(s)) return -1;
        return atoi(s);
    }
    return -1;
}

bool queueMqtt(const char* topic, const char* payload, const char* what) {
    MqttPubReq req;
    strlcpy(req.topic, topic, sizeof(req.topic));
    if (strlen(payload) >= sizeof(req.payload)) {
        Serial.printf("⚠️ %s too long for MQTT buffer — dropped\n", what);
        return false;
    }
    strlcpy(req.payload, payload, sizeof(req.payload));
    Serial.printf("📤 %s → AWS: %s\n", what, req.payload);
    if (xQueueSend(mqttPubQueue, &req, pdMS_TO_TICKS(100)) != pdTRUE) {
        diag.mqttPubFail++;
        Serial.printf("⚠️ mqttPubQueue full — %s dropped\n", what);
        return false;
    }
    return true;
}

bool queueMqttDoc(const char* topic, JsonDocument& doc, const char* what) {
    char buf[sizeof(MqttPubReq::payload)];
    if (measureJson(doc) >= sizeof(buf)) {
        Serial.printf("⚠️ %s too long for MQTT buffer — dropped\n", what);
        return false;
    }
    serializeJson(doc, buf, sizeof(buf));
    return queueMqtt(topic, buf, what);
}

// =============================================================================
//  SECTION 15 — SINGLE LoRa TASK  (Core 0, pri 3)
//  Mesh packets go out first; fixed-address packets wait for an idle mesh.
//  Every transmission is gated by a NON-BLOCKING listen-before-talk: while the
//  channel is busy the task keeps receiving, then transmits once it is clear
//  (or after LBT_MAX_WAIT_MS, so nothing starves).
// =============================================================================

static bool channelBusy() { return LoRa.isChannelActive(); } // RadioHead CAD

static bool txAllowed() {
    static uint32_t busySince = 0;
    if (!channelBusy()) { busySince = 0; return true; }
    uint32_t now = millis();
    if (!busySince) { busySince = now ? now : 1; diag.lbtDeferrals++; return false; }
    if (now - busySince >= LBT_MAX_WAIT_MS) { busySince = 0; return true; }
    return false;
}

static void loraDoTx(LoRaTxPacket& pkt) {
    LoRa.idle();
    LoRa.beginPacket();
    LoRa.write(pkt.dest);
    LoRa.write(pkt.src);
    LoRa.write(pkt.buf, pkt.len);
    if (LoRa.endPacket()) {
        diag.txSent++;
        Serial.printf("📡 LoRa TX → dest:0x%02X  src:0x%02X  len:%u\n",
                      pkt.dest, pkt.src, pkt.len);
    } else {
        diag.txFailed++;
        Serial.printf("⚠️ LoRa TX failed → dest:0x%02X len:%u\n", pkt.dest, pkt.len);
    }
    LoRa.receive();
}

void loraTask(void* param) {
    LoRa.receive();
    dState.loraActive = true;
    Serial.println("📻 LoRa task started — radio in RX mode");

    uint32_t lastWatchdog = millis();

    for (;;) {
        bool haveMesh  = uxQueueMessagesWaiting(meshTxQueue) > 0;
        bool haveFixed = !meshBusy && (uxQueueMessagesWaiting(txHiQueue) > 0 ||
                                       uxQueueMessagesWaiting(txLoQueue) > 0);
        if ((haveMesh || haveFixed) && txAllowed()) {
            LoRaTxPacket pkt;
            if (xQueueReceive(meshTxQueue, &pkt, 0) == pdTRUE) { loraDoTx(pkt); meshTxDoneMs = millis(); continue; }
            if (!meshBusy) {
                if (xQueueReceive(txHiQueue, &pkt, 0) == pdTRUE) { loraDoTx(pkt); continue; }
                if (xQueueReceive(txLoQueue, &pkt, 0) == pdTRUE) { loraDoTx(pkt); continue; }
            }
        }

        int packetSize = LoRa.parsePacket();
        if (packetSize >= 2) {
            LoRaRxPacket rx;
            rx.dest = LoRa.read();
            rx.src  = LoRa.read();

            int bodyLen = packetSize - 2;
            if (bodyLen > (int)(sizeof(rx.buf) - 1)) bodyLen = sizeof(rx.buf) - 1;
            rx.len = (uint16_t)LoRa.readBytes(rx.buf, bodyLen);
            rx.buf[rx.len] = '\0';
            rx.rssi = LoRa.packetRssi();
            rx.snr  = LoRa.packetSnr();

            lastLoRaRxMs      = millis();
            lastWatchdog      = millis();
            dState.loraRSSI   = rx.rssi;
            dState.loraActive = true;
            diag.rxTotal++;

            if (rx.dest != NODE3_ID && rx.dest != BROADCAST_ID) {
                diag.rxDroppedDest++;
            } else if (xQueueSend(rxQueue, &rx, 0) != pdTRUE) {
                Serial.printf("⚠️ rxQueue full — dropped src:0x%02X\n", rx.src);
            }
            LoRa.receive();
        }

        if ((millis() - lastWatchdog) >= LORA_WATCHDOG_MS) {
            Serial.println("⚠️ LoRa watchdog — reinitialising radio");
            dState.loraActive = false;
            reinitLoRaRadio();
            diag.radioReinits++;
            lastWatchdog = millis();
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// =============================================================================
//  SECTION 16 — TX QUEUE HELPERS
// =============================================================================

static bool enqueueTxRaw(QueueHandle_t q, uint8_t dest, uint8_t src,
                         const uint8_t* data, uint16_t len, bool dropOld) {
    LoRaTxPacket pkt;
    pkt.dest = dest;
    pkt.src  = src;
    pkt.len  = (len < sizeof(pkt.buf)) ? len : (uint16_t)sizeof(pkt.buf);
    memcpy(pkt.buf, data, pkt.len);

    if (xQueueSend(q, &pkt, 0) == pdTRUE) return true;
    diag.txQueueFull++;
    if (dropOld) {
        LoRaTxPacket discard;
        xQueueReceive(q, &discard, 0);
        return xQueueSend(q, &pkt, 0) == pdTRUE;
    }
    return false;
}

bool enqueueTxHi(uint8_t dest, uint8_t src, const uint8_t* d, uint16_t len) {
    return enqueueTxRaw(txHiQueue, dest, src, d, len, true);
}
bool enqueueTxLo(uint8_t dest, uint8_t src, const uint8_t* d, uint16_t len) {
    return enqueueTxRaw(txLoQueue, dest, src, d, len, false);
}
bool enqueueTxHiJson(uint8_t dest, uint8_t src, JsonDocument& doc) {
    char buf[256];
    uint16_t n = (uint16_t)serializeJson(doc, buf, sizeof(buf));
    return enqueueTxHi(dest, src, (const uint8_t*)buf, n);
}

// =============================================================================
//  SECTION 17 — MESH JOB ENGINE  (runs on appTask, one job at a time)
// =============================================================================

uint32_t routeTimeoutMs(uint8_t hops) {
    uint32_t t = 2UL * hops * HOP_BUDGET_MS + NODE_WORK_MS + HOP_FAIL_RECOVERY_MS + MESH_MARGIN_MS;
    return t < MESH_MIN_TIMEOUT_MS ? MESH_MIN_TIMEOUT_MS : t;
}
// ---- Repeat filter -----------------------------------------------------------
// The app resends a command every 2 min until it gets an answer. A repeat of a
// job that is still queued or in flight is ignored; the original job sends the
// one relay_ack / no_ack the app is waiting for.

static JobKey            jobKeys[MESH_JOB_QUEUE_DEPTH + 1];
static SemaphoreHandle_t jobKeyMutex = nullptr;

static bool jobKeyMatches(const JobKey& k, const MeshJob& j) {
    if (!k.used || k.kind != j.kind || k.vId != j.vId || k.motorMesh != j.motorMesh) return false;
    if (j.kind == MK_OTA) return true;
    return strcmp(k.valve, j.valve) == 0 && strcmp(k.cmd, j.cmd) == 0;
}

// 1 = new job registered, 0 = repeat of a pending job, -1 = no room.
static int claimJobKey(const MeshJob& j) {
    int result = -1;
    xSemaphoreTake(jobKeyMutex, portMAX_DELAY);
    int freeIdx = -1;
    for (int i = 0; i <= MESH_JOB_QUEUE_DEPTH; i++) {
        if (jobKeyMatches(jobKeys[i], j)) { result = 0; break; }
        if (!jobKeys[i].used && freeIdx < 0) freeIdx = i;
    }
    if (result != 0 && freeIdx >= 0) {
        JobKey& k = jobKeys[freeIdx];
        k.used      = true;
        k.kind      = j.kind;
        k.vId       = j.vId;
        k.motorMesh = j.motorMesh;
        strlcpy(k.valve, j.valve, sizeof(k.valve));
        strlcpy(k.cmd,   j.cmd,   sizeof(k.cmd));
        result = 1;
    }
    xSemaphoreGive(jobKeyMutex);
    return result;
}

static void releaseJobKey(const MeshJob& j) {
    xSemaphoreTake(jobKeyMutex, portMAX_DELAY);
    for (int i = 0; i <= MESH_JOB_QUEUE_DEPTH; i++) {
        if (jobKeyMatches(jobKeys[i], j)) { jobKeys[i].used = false; break; }
    }
    xSemaphoreGive(jobKeyMutex);
}

bool queueMeshJob(const MeshJob& j) {
    int claim = claimJobKey(j);
    if (claim == 0) {
        diag.meshRepeatsIgnored++;
        Serial.printf("⏭ Repeat of a pending %s for %s%u %s %s — ignored, the original will answer\n",
                      j.kind == MK_OTA ? "OTA" : "command", j.motorMesh ? "MOTOR " : "VId:",
                      j.vId, j.valve, j.cmd);
        return true;
    }
    if (claim < 0 || xQueueSend(meshJobQueue, &j, 0) != pdTRUE) {
        if (claim > 0) releaseJobKey(j);
        diag.meshJobsDropped++;
        Serial.println("❌ Mesh job queue full — dropped");
        return false;
    }
    Serial.printf("📥 Queued %s for %s%u msgId:%lu (%u waiting)\n",
                  j.kind == MK_OTA ? "OTA" : "command", j.motorMesh ? "MOTOR " : "VId:",
                  j.vId, (unsigned long)j.msgId,
                  (unsigned)uxQueueMessagesWaiting(meshJobQueue));
    return true;
}

void meshFinish() {
    releaseJobKey(meshTxn.job);
    meshTxn.active = false;
    meshBusy       = false;
    meshNextFree   = millis() + MESH_GUARD_MS;
}

// ---- Dynamic route (from node advertisements) ----
static bool buildReverseRoute(uint8_t current, bool *visited, uint8_t *reversePath,
                              uint8_t &count, uint32_t now) {
    if (current==NODE3_ID) return true;
    if (current==0 || count>=ROUTE_MAX_HOPS || visited[current] ||
        meshRouteSeen[current]==0 || now-meshRouteSeen[current]>ROUTE_STALE_MS)
        return false;

    visited[current]=true;
    reversePath[count++]=current;
    const uint8_t candidates[2] = { meshParent[current], meshBackupParent[current] };
    for (uint8_t k=0; k<2; ++k) {
        uint8_t parent=candidates[k];
        if (!parent || parent==current) continue;
        uint8_t savedCount=count;
        if (buildReverseRoute(parent,visited,reversePath,count,now)) return true;
        count=savedCount;
    }
    visited[current]=false;
    return false;
}

bool buildMeshPath(uint8_t target, uint8_t *path, uint8_t &pathLen) {
    uint8_t reversePath[ROUTE_MAX_HOPS];
    bool visited[256] = {};
    uint8_t count=0;
    if (!buildReverseRoute(target,visited,reversePath,count,millis()) || !count)
        return false;
    pathLen=count;
    for (uint8_t i=0;i<count;i++) path[i]=reversePath[count-1-i];
    return true;
}

void handleRouteAdvertisement(DynamicJsonDocument &doc, int rssi) {
    uint8_t origin=doc["originId"]|0;
    uint8_t parent=doc["parentId"]|0;
    uint8_t backup=doc["backupId"]|0;
    uint8_t cost=doc["cost"]|255;
    uint32_t seq=doc["seq"]|0;
    uint32_t boot=doc["bootId"]|0;
    if (origin<1 || origin>MAX_VALVES || origin==NODE3_ID || parent==0 || parent==origin || cost>ROUTE_MAX_HOPS || seq==0 || boot==0)
        return;
    if (meshRouteBoot[origin]==boot && meshRouteSeq[origin] &&
        (int32_t)(seq-meshRouteSeq[origin])<=0) return;
    meshRouteBoot[origin]=boot;
    meshRouteSeq[origin]=seq;
    meshParent[origin]=parent;
    meshBackupParent[origin]=backup;
    meshCost[origin]=cost;
    meshRouteSeen[origin]=millis();
    Serial.printf("[ROUTE] VId:%u parent:%u cost:%u RSSI:%d\n",origin,parent,cost,rssi);
}

static uint8_t  beaconNext = 1;
// Unicast to ONE valve per call (rotating). Every valve in range overhears it and
// learns "gateway = neighbour, cost 0", so no broadcast is needed.
void sendGatewayBeacon() {
    StaticJsonDocument<128> doc;
    doc["type"]="beacon"; doc["UId"]=DEVICE_ID; doc["root"]=NODE3_ID;
    doc["cost"]=0; doc["seq"]=++gatewayBeaconSeq;
    char buf[128];
    uint16_t n=(uint16_t)serializeJson(doc,buf,sizeof(buf));
    enqueueTxLo(beaconNext,NODE3_ID,(const uint8_t*)buf,n);
    beaconNext = (beaconNext >= MAX_VALVES) ? 1 : beaconNext + 1;
}

// ---- Static routes + route selection ----
enum { OPT_DYNAMIC = 0, OPT_DIRECT = 4 };   // 1..3 = static path 0..2, 4 = direct [vId]

static bool getStaticPath(uint8_t vId, uint8_t idx, uint8_t* path, uint8_t& len) {
    if (vId < 1 || vId > MAX_VALVES || idx >= MAX_STATIC_ALTS) return false;
    const StaticRoute& r = STATIC_ROUTES[vId][idx];
    if (!r.len || r.len > ROUTE_MAX_HOPS) return false;
    memcpy(path, r.hop, r.len); len = r.len;
    return true;
}

// Picks the next untried, different route. With allowReuse it falls back to
// re-sending on the last route (plain retry). Returns false when nothing is left.
static bool selectRoute(MeshTxn& x, uint8_t* path, uint8_t& len, bool allowReuse) {
    const MeshJob& j = x.job;
    while (x.option <= OPT_DIRECT) {
        uint8_t o = x.option++;
        bool ok;
        if (o == OPT_DYNAMIC)     ok = USE_DYNAMIC_ROUTES && buildMeshPath(j.vId, path, len);
        else if (o == OPT_DIRECT) { path[0] = j.vId; len = 1; ok = (j.vId >= 1 && j.vId <= MAX_VALVES); }
        else                      ok = getStaticPath(j.vId, o - 1, path, len);
        if (!ok) continue;
        if (len == x.lastLen && memcmp(path, x.lastPath, len) == 0) continue;   // same as last
        memcpy(x.lastPath, path, len); x.lastLen = len;
        Serial.printf("[ROUTE] VId:%u option %u, %u hops\n", j.vId, o, len);
        return true;
    }
    if (allowReuse && x.lastLen) {
        memcpy(path, x.lastPath, x.lastLen); len = x.lastLen;
        Serial.printf("[ROUTE] VId:%u retrying same route, %u hops\n", j.vId, len);
        return true;
    }
    return false;
}

static void meshSendLast() {
    if (xQueueSend(meshTxQueue, &meshTxn.lastPkt, pdMS_TO_TICKS(50)) != pdTRUE)
        Serial.println("⚠️ meshTxQueue full — not sent");
}

void meshTransmit(bool allowReuse = true) {
    MeshJob& j = meshTxn.job;

    if (j.motorMesh) {                       // motor OTA: separate fixed-address device
        LoRaTxPacket motorPkt;
        motorPkt.dest = BROADCAST_ID; motorPkt.src = NODE3_ID;   // 0xD1: motor firmware unchanged
        motorPkt.len = j.payloadLen; memcpy(motorPkt.buf, j.payload, j.payloadLen);
        if (xQueueSend(meshTxQueue, &motorPkt, pdMS_TO_TICKS(50)) != pdTRUE)
            Serial.println("[MESH] Motor OTA TX queue full");
        meshTxn.hopAcked = true;
        meshTxn.deadline = millis() + MOTOR_OTA_TIMEOUT_MS;
        return;
    }

    uint8_t path[ROUTE_MAX_HOPS]; uint8_t pathLen = 0;
    if (!selectRoute(meshTxn, path, pathLen, allowReuse)) {
        Serial.printf("[ROUTE] No further route to VId:%u\n", j.vId);
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }

    StaticJsonDocument<768> doc;
    if (deserializeJson(doc, j.payload, j.payloadLen) != DeserializationError::Ok) {
        Serial.println("[MESH] Stored job JSON parse failed");
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }

    LoRaTxPacket& pkt = meshTxn.lastPkt;
    JsonArray p = doc.createNestedArray("path");
    for (uint8_t i = 0; i < pathLen; i++) p.add(path[i]);
    doc["pathIndex"] = 0;
    pkt.dest = path[0];                      // unicast to the first hop

    char out[256];
    size_t n = serializeJson(doc, out, sizeof(out));
    if (n == 0 || n > LORA_MAX_BODY) {
        Serial.printf("[MESH] Packet %u B exceeds LoRa payload limit\n", (unsigned)n);
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }
    pkt.src = NODE3_ID; pkt.len = (uint16_t)n; memcpy(pkt.buf, out, n);

    meshBusy = true;
    meshSendLast();

    meshTxn.hopAcked = false;
    meshTxn.hopAckDeadline = millis() + HOP_ACK_MS;
    uint32_t to = routeTimeoutMs(pathLen);
    meshTxn.deadline = millis() + to;
    Serial.printf("📡 [Attempt %u/%d] %s %s → VId:%u via 0x%02X msgId:%lu timeout:%lus\n",
                  meshTxn.attempt, MESH_ATTEMPTS,
                  j.kind == MK_OTA ? "OTA" : "CMD", j.valve, j.vId, pkt.dest,
                  (unsigned long)j.msgId, (unsigned long)(to / 1000));
}

// no_ack / ota_no_ack messages.
void meshFail() {
    MeshJob& j = meshTxn.job;
    char res[22];
    if (j.kind == MK_CMD) {
        StaticJsonDocument<256> doc;
        doc["type"]     = "no_ack";
        doc["UId"]      = DEVICE_ID;
        doc["VId"]      = j.vId;
        doc["device"]   = j.deviceId;
        doc["actuator"] = "valve";
        doc["attempts"] = MESH_ATTEMPTS;
        Serial.printf("❌ NO ACK — VId:%u (%s) after %d attempts\n", j.vId, j.deviceId, MESH_ATTEMPTS);
        queueMqttDoc(publish_topic, doc, "no_ack");
        diag.cmdNoAck++;
        setError(ERR_NO_ACK);
        snprintf(res, sizeof(res), "V%u NO ACK", j.vId);
    } else {
        Serial.printf("❌ OTA — all attempts exhausted for %s\n", j.deviceId);
        publishOtaAck(false, j.deviceId, j.nodeType, "no ack after all attempts");
        if (j.motorMesh) snprintf(res, sizeof(res), "MOTOR OTA NO ACK");
        else             snprintf(res, sizeof(res), "OTA%u NO ACK", j.vId);
    }
    setRetryResult(res);
    meshFinish();
}

void meshTick() {
    uint32_t now = millis();

    if (!meshTxn.active) {
        if ((int32_t)(now - meshNextFree) < 0) return;
        MeshJob job;
        if (xQueueReceive(meshJobQueue, &job, 0) != pdTRUE) return;
        meshTxn.active = true;  meshTxn.job = job;
        meshTxn.attempt = 1;    meshTxn.option = 0;
        meshTxn.lastLen = 0;
        meshTxn.hopRetries = 0; meshTxn.hopAcked = false;
        meshBusy = true;

        char cmdStr[32];
        if (job.kind == MK_CMD) {
            snprintf(cmdStr, sizeof(cmdStr), "V%u %s %s", job.vId, job.valve, job.cmd);
        }
        else if (job.motorMesh)  snprintf(cmdStr, sizeof(cmdStr), "Motor OTA");
        else                     snprintf(cmdStr, sizeof(cmdStr), "V%u OTA", job.vId);
        strlcpy((char*)dState.lastCmd, cmdStr, sizeof(dState.lastCmd));
        clearError();
        meshTransmit();
        return;
    }

    // First hop silent: retry that link twice, then switch route at once.
    // The wait is counted from when the packet actually left the radio.
    if (!meshTxn.hopAcked && (int32_t)(meshTxDoneMs + HOP_ACK_MS - meshTxn.hopAckDeadline) > 0)
        meshTxn.hopAckDeadline = meshTxDoneMs + HOP_ACK_MS;
    if (!meshTxn.hopAcked && (int32_t)(now - meshTxn.hopAckDeadline) >= 0) {
        if (meshTxn.hopRetries < 2) {
            meshTxn.hopRetries++;
            Serial.printf("[MESH] First-hop ACK missing; retry link %u/2\n", meshTxn.hopRetries);
            meshSendLast();
            meshTxn.hopAckDeadline = now + HOP_ACK_MS;
            return;
        }
        Serial.println("[MESH] First hop dead — switching route now");
        meshTxn.hopRetries = 0;
        meshTransmit(false);                 // only a NEW route; otherwise wait for the next attempt
        return;
    }

    if ((int32_t)(now - meshTxn.deadline) < 0) return;

    if (meshTxn.attempt >= MESH_ATTEMPTS) { meshFail(); return; }
    meshTxn.attempt++;
    meshTxn.hopRetries = 0;
    diag.cmdRetries++;
    Serial.println("🔁 Retry with the same msgId");
    meshTransmit();
}

// =============================================================================
//  SECTION 18 — COMMAND HELPERS
// =============================================================================

void enqueueValveCommand(uint8_t vId, const String& device, const String& valve,
                         const String& cmd, const String& fid, const String& bid) {
    if (vId < 1 || vId > MAX_VALVES) {
        Serial.printf("⚠️ enqueueValveCommand: bad VId %d\n", vId);
        return;
    }

    MeshJob j = {};
    j.kind      = MK_CMD;
    j.vId       = vId;
    j.msgId     = newMsgId();

    StaticJsonDocument<256> doc;
    doc["type"]    = "command_broadcast";
    doc["UId"]     = DEVICE_ID;
    doc["VId"]     = j.vId;
    doc["msgId"]   = j.msgId;
    doc["hop"]     = MESH_HOP_COUNT;
    doc["device"]  = device;
    doc["valve"]   = valve;
    doc["command"] = cmd;
    if (fid.length()) doc["FId"] = fid;
    if (bid.length()) doc["BId"] = bid;

    if (measureJson(doc) > LORA_MAX_BODY - RELAY_HEADROOM) {
        Serial.println("❌ Valve CMD too long for LoRa — dropped");
        return;
    }
    j.payloadLen = (uint16_t)serializeJson(doc, j.payload, sizeof(j.payload));

    strlcpy(j.deviceId, device.c_str(), sizeof(j.deviceId));
    String valveNorm = valve; valveNorm.toUpperCase();
    String cmdNorm   = cmd;   cmdNorm.toLowerCase();
    strlcpy(j.valve, valveNorm.c_str(), sizeof(j.valve));
    strlcpy(j.cmd,   cmdNorm.c_str(),   sizeof(j.cmd));

    queueMeshJob(j);
}

void enqueueMotorCommand(const String& device, const String& state,
                         const String& fid, const String& bid) {
    StaticJsonDocument<256> doc;
    doc["type"]   = "command_broadcast";
    doc["UId"]    = DEVICE_ID;
    doc["device"] = device;
    doc["state"]  = state;
    if (fid.length()) doc["FId"] = fid;
    if (bid.length()) doc["BId"] = bid;

    char buf[256];
    uint16_t n = (uint16_t)serializeJson(doc, buf, sizeof(buf));

    if (enqueueTxLo(NODE6_ID, NODE3_ID, (const uint8_t*)buf, n)) {
        Serial.printf("📡 [Attempt 1/3] MOTOR CMD → node:0x%02X  dev:%s  state:%s\n",
                      NODE6_ID, device.c_str(), state.c_str());

        char cmdStr[32];
        snprintf(cmdStr, sizeof(cmdStr), "Motor %s", state.c_str());
        strlcpy((char*)dState.lastCmd, cmdStr, sizeof(dState.lastCmd));
        clearError();

        armRetry(PENDING_MOTOR_IDX, NODE6_ID, device.c_str(), "motor", buf, n);
    }
}

void enqueueMqttStatus(bool connected) {
    StaticJsonDocument<128> doc;
    doc["type"]  = "mqtt";
    doc["state"] = connected ? "connected" : "failed";
    enqueueTxHiJson(NODE6_ID, NODE3_ID, doc);
}

// =============================================================================
//  SECTION 19 — MQTT CALLBACK  (runs inside modem.mqtt_handle() on mqttTask)
// =============================================================================

// QoS 1 is "at least once": AWS may deliver the same message twice (e.g. after a
// reconnect). Identical topic+payload seen within MQTT_DUP_WINDOW_MS is ignored.
// The app's own 2-minute resends are outside the window and still handled.
#define MQTT_DUP_WINDOW_MS  30000UL
static bool mqttIsDuplicate(const char* topic, const uint8_t* payload, uint32_t len) {
    static uint32_t hashes[8] = {};
    static uint32_t seenAt[8] = {};
    static uint8_t  cursor    = 0;
    uint32_t h = 2166136261UL;                               // FNV-1a
    for (const char* t = topic; *t; t++) { h ^= (uint8_t)*t; h *= 16777619UL; }
    for (uint32_t i = 0; i < len; i++)    { h ^= payload[i];  h *= 16777619UL; }
    uint32_t now = millis();
    for (uint8_t i = 0; i < 8; i++)
        if (seenAt[i] && hashes[i] == h && now - seenAt[i] < MQTT_DUP_WINDOW_MS) return true;
    hashes[cursor] = h; seenAt[cursor] = now ? now : 1;
    cursor = (cursor + 1) % 8;
    return false;
}

void mqttCallback(const char* topic, const uint8_t* payload, uint32_t len) {
    if (mqttIsDuplicate(topic, payload, len)) {
        Serial.printf("⏭ Duplicate MQTT delivery on [%s] — ignored\n", topic);
        return;
    }
    char msgBuf[512];
    uint32_t n = (len < sizeof(msgBuf) - 1) ? len : sizeof(msgBuf) - 1;
    memcpy(msgBuf, payload, n);
    msgBuf[n] = '\0';

    Serial.printf("\n📥 MQTT IN [%s]: %s\n", topic, msgBuf);

    DynamicJsonDocument doc(512);
    if (deserializeJson(doc, msgBuf) != DeserializationError::Ok) {
        Serial.println("⚠️ MQTT JSON parse error");
        setError(ERR_JSON_PARSE);
        return;
    }

    if (strcmp(doc["UId"] | "", DEVICE_ID) != 0) {
        Serial.println("⏭ UId mismatch — ignoring");
        return;
    }

    if (strcmp(topic, ota_subscribe_topic) == 0) {
        handleOtaCommand(doc);
        return;
    }

    if (strcmp(doc["type"] | "", "command_broadcast") != 0) {
        Serial.printf("⏭ Unhandled MQTT type: '%s'\n", doc["type"] | "");
        return;
    }

    const char* device = doc["device"] | "";

    if (doc.containsKey("valve")) {
        // ---- Multi-target: "VIds":[1,3,7] ----
        uint16_t mask = 0;
        if (doc["VIds"].is<JsonArray>()) {
            for (JsonVariant v : doc["VIds"].as<JsonArray>()) {
                int id = v.as<int>();
                if (id >= 1 && id <= MAX_VALVES) mask |= (1u << id);
            }
        }
        if (mask) {
            const char* valve = doc["valve"]   | "";
            const char* cmd   = doc["command"] | "";
            const char* fid   = doc["FId"]     | "";
            const char* bid   = doc["BId"]     | "";
            if (!strlen(valve)) { Serial.println("⚠️ Missing 'valve' value"); return; }
            for (uint8_t v = 1; v <= MAX_VALVES; v++)          // one routed job per valve
                if ((mask >> v) & 1) enqueueValveCommand(v, device, valve, cmd, fid, bid);
            return;
        }

        // ---- Single target ----
        int vId = parseVId(doc);
        if (vId < 1 || vId > MAX_VALVES) {
            Serial.println("⚠️ command_broadcast: missing/invalid VId for valve command");
            return;
        }
        const char* valve = doc["valve"]   | "";
        const char* cmd   = doc["command"] | "";
        const char* fid   = doc["FId"]     | "";
        const char* bid   = doc["BId"]     | "";
        if (!strlen(valve)) { Serial.println("⚠️ Missing 'valve' value"); return; }
        enqueueValveCommand((uint8_t)vId, device, valve, cmd, fid, bid);

    } else if (doc.containsKey("state")) {
        const char* state = doc["state"] | "";
        const char* fid   = doc["FId"]   | "";
        const char* bid   = doc["BId"]   | "";
        if (!strlen(state)) { Serial.println("⚠️ Missing 'state' value"); return; }
        enqueueMotorCommand(device, state, fid, bid);

    } else {
        Serial.println("⚠️ command_broadcast: no 'valve' or 'state' field");
    }
}

// =============================================================================
//  SECTION 19b — OTA HANDLING
//
//  "OTA/mode" payload from AWS:
//  { "UId":"66","FId":"...","BId":"...",
//    "device":"valve node"|"motor node"|"VMC gateway",
//    "VId":7, "wifi_ssid":"farm-ap","wifi_pass":"secret","url":"https://.../node.bin" }
// =============================================================================

void publishOtaAck(bool success, const char* deviceId, const char* nodeType, const char* detail) {
    StaticJsonDocument<256> doc;
    doc["type"]   = success ? "ota_ack" : "ota_no_ack";
    doc["UId"]    = DEVICE_ID;
    doc["device"] = deviceId;
    doc["node"]   = nodeType;
    if (detail && strlen(detail)) doc["detail"] = detail;
    queueMqttDoc(publish_ota_topic, doc, success ? "ota_ack" : "ota_no_ack");
}

void enqueueMeshOta(DynamicJsonDocument& doc, int vId, bool motorMesh) {
    const char* deviceType = doc["device"] | "";
    const char* url = doc["url"] | "";
    if (!strlen(url)) {
        Serial.println("⚠️ OTA: missing 'url' field");
        publishOtaAck(false, doc["UId"] | DEVICE_ID, deviceType, "missing url");
        return;
    }

    MeshJob j = {};
    j.kind      = MK_OTA;
    j.vId       = (uint8_t)vId;
    j.motorMesh = motorMesh;
    j.msgId     = newMsgId();
    strlcpy(j.deviceId, doc["UId"] | DEVICE_ID, sizeof(j.deviceId));
    strlcpy(j.nodeType, deviceType, sizeof(j.nodeType));

    const char* fid = doc["FId"] | "";
    const char* bid = doc["BId"] | "";

    StaticJsonDocument<384> pkt;
    pkt["type"]  = "ota";
    pkt["UId"]   = DEVICE_ID;
    pkt["VId"]   = vId;
    pkt["msgId"] = j.msgId;
    pkt["hop"]   = MESH_HOP_COUNT;
    pkt["url"]   = url;
    if (doc.containsKey("wifi_ssid")) pkt["wifi"] = doc["wifi_ssid"];
    if (doc.containsKey("wifi_pass")) pkt["pass"] = doc["wifi_pass"];
    if (strlen(fid)) pkt["FId"] = fid;
    if (strlen(bid)) pkt["BId"] = bid;

    if (measureJson(pkt) > LORA_MAX_BODY - RELAY_HEADROOM) {
        Serial.printf("❌ OTA packet %u B — too large to relay, shorten the URL\n",
                      (unsigned)measureJson(pkt));
        publishOtaAck(false, j.deviceId, deviceType, "payload too large");
        return;
    }
    j.payloadLen = (uint16_t)serializeJson(pkt, j.payload, sizeof(j.payload));

    if (!queueMeshJob(j))
        publishOtaAck(false, j.deviceId, deviceType, "tx queue full");
}

void selfOtaUpdate(const char* deviceType, const char* uid,
                   const char* ssid, const char* pass, const char* url) {
    if (!ssid || !strlen(ssid) || !pass || !strlen(pass)) {
        Serial.println("❌ Gateway OTA: missing wifi_ssid/wifi_pass");
        publishOtaAck(false, uid, deviceType, "missing wifi credentials");
        return;
    }

    Serial.printf("📶 Gateway OTA: joining WiFi '%s'...\n", ssid);
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, pass);

    uint32_t deadline = millis() + 20000UL;
    while (WiFi.status() != WL_CONNECTED && millis() < deadline) vTaskDelay(pdMS_TO_TICKS(500));

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("❌ Gateway OTA: WiFi join failed/timed out");
        publishOtaAck(false, uid, deviceType, "wifi join failed");
        WiFi.mode(WIFI_OFF);
        return;
    }

    Serial.printf("✅ WiFi joined, IP: %s — downloading %s\n",
                  WiFi.localIP().toString().c_str(), url);
    Serial.printf("Free heap before OTA: %u bytes\n", ESP.getFreeHeap());

    const int MAX_ATTEMPTS = 3;
    t_httpUpdate_return result = HTTP_UPDATE_FAILED;

    for (int attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
        Serial.printf("Gateway OTA attempt %d/%d...\n", attempt, MAX_ATTEMPTS);
        WiFiClientSecure client;
        client.setInsecure();
        client.setTimeout(15000);
        httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
        httpUpdate.rebootOnUpdate(true);
        result = httpUpdate.update(client, url);
        if (result == HTTP_UPDATE_OK) break;
        Serial.printf("  attempt %d failed: %d %s\n", attempt,
                      httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
        if (attempt < MAX_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(3000));
    }

    if (result == HTTP_UPDATE_FAILED)
        publishOtaAck(false, uid, deviceType, httpUpdate.getLastErrorString().c_str());
    else if (result == HTTP_UPDATE_NO_UPDATES)
        publishOtaAck(false, uid, deviceType, "no update available at url");

    WiFi.mode(WIFI_OFF);
}

void otaTask(void* param) {
    for (;;) {
        SelfOtaJob job;
        if (xQueueReceive(otaJobQueue, &job, portMAX_DELAY) == pdTRUE) {
            Serial.println("🚀 otaTask: starting self-OTA job");
            selfOtaUpdate(job.deviceType, job.uid, job.ssid, job.pass, job.url);
        }
    }
}

void handleOtaCommand(DynamicJsonDocument& doc) {
    const char* deviceType = doc["device"] | "";
    if (!strlen(deviceType)) {
        Serial.println("⚠️ OTA: missing 'device' field");
        return;
    }

    if (strcasecmp(deviceType, "valve node") == 0) {
        int vId = parseVId(doc);
        if (vId < 1 || vId > MAX_VALVES) {
            Serial.println("⚠️ OTA: missing/invalid VId for valve node target");
            publishOtaAck(false, doc["UId"] | DEVICE_ID, deviceType, "missing VId");
            return;
        }
        enqueueMeshOta(doc, vId, false);
        return;
    }

    if (strcasecmp(deviceType, "motor node") == 0) {
        enqueueMeshOta(doc, MOTOR_MESH_VID, true);
        return;
    }

    if (strcasecmp(deviceType, "VMC gateway") != 0 &&
        strcasecmp(deviceType, "VMCgateway")  != 0) {
        Serial.printf("⚠️ OTA: unrecognized device type '%s' — rejecting\n", deviceType);
        publishOtaAck(false, doc["UId"] | DEVICE_ID, deviceType, "unrecognized device type");
        return;
    }

    const char* url = doc["url"] | "";
    if (!strlen(url)) {
        publishOtaAck(false, doc["UId"] | DEVICE_ID, deviceType, "missing url");
        return;
    }

    SelfOtaJob job;
    strlcpy(job.deviceType, deviceType, sizeof(job.deviceType));
    strlcpy(job.uid,  doc["UId"] | DEVICE_ID,  sizeof(job.uid));
    strlcpy(job.ssid, doc["wifi_ssid"] | "",   sizeof(job.ssid));
    strlcpy(job.pass, doc["wifi_pass"] | "",   sizeof(job.pass));
    strlcpy(job.url,  url,                     sizeof(job.url));

    if (xQueueSend(otaJobQueue, &job, 0) != pdTRUE)
        publishOtaAck(false, job.uid, deviceType, "OTA already in progress");
    else
        Serial.println("📨 Self-OTA job queued — handing off to otaTask");
}

// =============================================================================
//  SECTION 20 — MQTT CONNECT  (A7670)
// =============================================================================

// Starts the modem's MQTT service. Needed at boot AND after every modem
// restart — a restart stops the service, so reconnects would fail until the
// next watchdog without this.
void modemMqttServiceStart() {
    modem.mqtt_begin(true);
    modem.sendAT("+CMQTTCFG=\"keepalive\",0," + String(MQTT_KEEPALIVE_S));
    modem.waitResponse(2000);
    modem.mqtt_set_callback(mqttCallback);
}

// Plain A7670 AT command, so it works with any TinyGSM fork version.
void modemMqttDisconnect() {
    modem.sendAT("+CMQTTDISC=0,60");
    modem.waitResponse(3000);
}

bool mqttConnectOnce() {
    // For a persistent session, edit the TinyGSM fork once: in its A76xx MQTT
    // file, find the line that builds  AT+CMQTTCONNECT=<idx>,"tcp://...",<keepalive>,1
    // and change the last ",1" (clean_session) to ",0".
    modem.mqtt_set_certificate(root_ca, certificate, privateKey);
    if (!modem.mqtt_connect(0, broker, broker_port, client_id, NULL, NULL, MQTT_KEEPALIVE_S)) return false;
    modem.mqtt_set_callback(mqttCallback);
    modem.mqtt_subscribe(0, subscribe_topic, MQTT_QOS);
    modem.mqtt_subscribe(0, ota_subscribe_topic, MQTT_QOS);
    return true;
}

// =============================================================================
//  SECTION 21 — MQTT TASK  (Core 1, pri 3)
// =============================================================================

void mqttTask(void* param) {

    pinMode(MODEM_PWKEY, OUTPUT);
    digitalWrite(MODEM_PWKEY, LOW);
    vTaskDelay(pdMS_TO_TICKS(1500));
    digitalWrite(MODEM_PWKEY, HIGH);
    vTaskDelay(pdMS_TO_TICKS(5000));

    Serial.println("📶 Modem booting...");
    modem.init();
    vTaskDelay(pdMS_TO_TICKS(500));
    Serial.println("📶 Modem: " + modem.getModemInfo());

    modem.sendAT("+CNMP=38");          // LTE only
    modem.waitResponse();

    Serial.println("📶 Waiting for network...");
    uint32_t netDeadline = millis() + 90000UL;
    while (!modem.waitForNetwork(5000)) {
        Serial.println("⏳ Registering...");
        dState.gsmRSSI = modem.getSignalQuality();
        if (millis() > netDeadline) {
            Serial.println("🔄 Network timeout — restarting modem");
            modem.restart();
            vTaskDelay(pdMS_TO_TICKS(5000));
            netDeadline = millis() + 90000UL;
        }
    }
    Serial.println("✅ Network registered");

    while (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
        Serial.println("⏳ GPRS retry 5 s...");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    Serial.println("✅ GPRS connected | IP: " + modem.localIP().toString());

    modem.NTPServerSync("pool.ntp.org", 20);   // TLS needs a correct clock
    vTaskDelay(pdMS_TO_TICKS(2000));
    Serial.println("✅ NTP done");

    modemMqttServiceStart();

    enum State { CONNECTING, CONNECTED };
    State    state         = CONNECTING;
    uint32_t retryDelay    = MQTT_RETRY_MIN_MS;
    uint32_t nextRetry     = 0;
    uint32_t lastHandleMs  = 0;
    uint32_t lastSuccessMs = millis();
    uint32_t lastCsqMs     = 0;
    uint32_t lastLinkChkMs = 0;
    uint8_t  linkMisses    = 0;
    uint8_t  connFails     = 0;
    bool     notified      = false;
    uint8_t  failCount     = 0;

    for (;;) {
        uint32_t now = millis();

        if (now - lastHandleMs >= 10) {
            lastHandleMs = now;
            modem.mqtt_handle();
        }

        if (now - lastCsqMs >= 10000UL) {
            lastCsqMs      = now;
            dState.gsmRSSI = modem.getSignalQuality();
        }

        if (state == CONNECTED) {
            MqttPubReq req;
            if (xQueueReceive(mqttPubQueue, &req, 0) == pdTRUE) {
                if (modem.mqtt_publish(0, req.topic, req.payload, MQTT_QOS)) {
                    diag.mqttPubOk++;
                    failCount = 0;
                    Serial.printf("✅ Published → [%s]: %s\n", req.topic, req.payload);
                } else {
                    diag.mqttPubFail++;
                    Serial.println("❌ Publish failed — re-queuing");
                    xQueueSendToFront(mqttPubQueue, &req, 0);
                    if (++failCount >= MAX_MQTT_FAILURES) {
                        failCount         = 0;
                        notified          = false;
                        state             = CONNECTING;
                        mqttOnline        = false;
                        dState.mqttOnline = false;
                        modemMqttDisconnect();
                        nextRetry         = now + 2000UL;
                    }
                }
            }
        }

        switch (state) {
        case CONNECTING:
            if ((int32_t)(now - nextRetry) < 0) break;

            if ((now - lastSuccessMs) > LTE_WATCHDOG_MS) {
                diag.lteWatchdogFires++;
                Serial.println("🔄 LTE watchdog — restarting modem");
                modem.restart();
                vTaskDelay(pdMS_TO_TICKS(5000));
                modem.waitForNetwork(15000);
                modem.gprsConnect(apn, gprsUser, gprsPass);
                modem.NTPServerSync("pool.ntp.org", 20);
                vTaskDelay(pdMS_TO_TICKS(1000));
                modemMqttServiceStart();           // restart stopped the MQTT service
                connFails     = 0;
                lastSuccessMs = millis();
                retryDelay    = MQTT_RETRY_MIN_MS;
                nextRetry     = 0;
                break;
            }

            Serial.println("🔌 MQTT connecting...");
            if (mqttConnectOnce()) {
                state             = CONNECTED;
                retryDelay        = MQTT_RETRY_MIN_MS;
                lastSuccessMs     = millis();
                notified          = false;
                failCount         = 0;
                connFails         = 0;
                linkMisses        = 0;
                lastLinkChkMs     = millis();
                mqttOnline        = true;
                dState.mqttOnline = true;
                diag.mqttReconnects++;
                Serial.printf("✅ MQTT connected (QoS %d, keepalive %d s)\n", MQTT_QOS, MQTT_KEEPALIVE_S);
            } else {
                mqttOnline        = false;
                dState.mqttOnline = false;
                // Usually the data link itself went away: bring it back now
                // instead of waiting for the 10-minute LTE watchdog.
                if (++connFails >= 2 && !modem.isGprsConnected()) {
                    Serial.println("📶 Data link down — reconnecting GPRS");
                    modem.gprsConnect(apn, gprsUser, gprsPass);
                    modemMqttServiceStart();
                }
                Serial.printf("❌ MQTT connect failed — retry in %lu s\n", retryDelay / 1000);
                nextRetry  = millis() + retryDelay;
                retryDelay = min(retryDelay * 2, (uint32_t)MQTT_RETRY_MAX_MS);
            }
            break;

        case CONNECTED:
            // Ask the modem every 2 s, not every 10 ms (that flooded the AT port
            // while incoming messages were arriving). Two misses in a row = down.
            if (now - lastLinkChkMs >= MQTT_LINK_CHECK_MS) {
                lastLinkChkMs = now;
                linkMisses = modem.mqtt_connected() ? 0 : (uint8_t)(linkMisses + 1);
            }
            if (linkMisses >= 2) {
                linkMisses = 0;
                Serial.println("⚠️ MQTT dropped — reconnecting in 2 s");
                mqttOnline        = false;
                dState.mqttOnline = false;
                enqueueMqttStatus(false);
                notified   = false;
                state      = CONNECTING;
                retryDelay = MQTT_RETRY_MIN_MS;
                nextRetry  = now + 2000UL;
                break;
            }
            if (!notified) {
                enqueueMqttStatus(true);
                notified = true;
            }
            lastSuccessMs = now;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// =============================================================================
//  SECTION 22 — MOTOR RETRY HELPERS  (unchanged)
// =============================================================================

void armRetry(int idx, uint8_t dest, const char* device,
              const char* actuator, const char* jsonBuf, uint16_t len) {
    PendingCmd& p = pendingCmd[idx];
    p.active      = true;
    p.destNode    = dest;
    p.retryCount  = 0;
    p.nextRetryMs = millis() + CMD_RETRY_MS;
    p.payloadLen  = len;
    memset(p.ackJson, 0, sizeof(p.ackJson));
    memcpy(p.payload, jsonBuf, len);
    strlcpy(p.deviceId, device,   sizeof(p.deviceId));
    strlcpy(p.actuator, actuator, sizeof(p.actuator));

    Serial.printf("⏱ Waiting for ACK — %s (%s) — timeout in %lu s\n",
                  device, actuator, CMD_RETRY_MS / 1000);
}

void publishAck(int idx) {
    queueMqtt(publish_topic, pendingCmd[idx].ackJson, "relay_ack");
    clearPending(idx);
}

void publishNoAck(int idx) {
    PendingCmd& p = pendingCmd[idx];

    StaticJsonDocument<256> doc;
    doc["type"]     = "no_ack";
    doc["UId"]      = DEVICE_ID;
    doc["device"]   = p.deviceId;
    doc["actuator"] = p.actuator;
    doc["attempts"] = CMD_MAX_RETRIES + 1;

    Serial.printf("❌ NO ACK — %s (%s) after %d attempts\n",
                  p.deviceId, p.actuator, CMD_MAX_RETRIES + 1);
    queueMqttDoc(publish_topic, doc, "no_ack");

    setError(ERR_NO_ACK);
    setRetryResult("MOTOR NO ACK");
    diag.cmdNoAck++;
    clearPending(idx);
}

void clearPending(int idx) {
    pendingCmd[idx].active = false;
}

// =============================================================================
//  SECTION 23 — ACK HANDLERS
// =============================================================================

// Motor (fixed address) — unchanged.
void handleLoRaAck(DynamicJsonDocument& loraDoc, uint8_t srcNode) {
    PendingCmd& p = pendingCmd[PENDING_MOTOR_IDX];

    if (!p.active) {
        Serial.printf("⏭ Duplicate/stale ACK from 0x%02X — motor slot already cleared\n", srcNode);
        return;
    }

    int attemptNum = p.retryCount + 1;
    Serial.printf("✅ ACK received on attempt %d/3 from %s (%s)\n",
                  attemptNum, p.deviceId, p.actuator);

    if      (attemptNum == 1) diag.cmdAckAttempt1++;
    else if (attemptNum == 2) diag.cmdAckAttempt2++;
    else                      diag.cmdAckAttempt3++;

    clearError();

    char result[22];
    snprintf(result, sizeof(result), "MOTOR ACK %d/%d", attemptNum, CMD_MAX_RETRIES + 1);
    setRetryResult(result);

    StaticJsonDocument<320> mqttDoc;
    mqttDoc["type"]   = "relay_ack";
    mqttDoc["UId"]    = DEVICE_ID;
    mqttDoc["device"] = loraDoc["from"];

    const char* rawStatus = loraDoc["status"] | "";
    mqttDoc["actuator"] = "motor";
    mqttDoc["node"]     = loraDoc["node"];
    if      (strcasecmp(rawStatus, "Motor On")  == 0) mqttDoc["state"] = "on";
    else if (strcasecmp(rawStatus, "Motor Off") == 0) mqttDoc["state"] = "off";
    else                                               mqttDoc["state"] = rawStatus;

    if (loraDoc.containsKey("FId")) mqttDoc["FId"] = loraDoc["FId"];
    if (loraDoc.containsKey("BId")) mqttDoc["BId"] = loraDoc["BId"];

    serializeJson(mqttDoc, p.ackJson, sizeof(p.ackJson));
    publishAck(PENDING_MOTOR_IDX);
}

// Valve-mesh "ack" and "ota_ack" (VId + replyTo), matched to the job in flight.
void handleMeshAck(DynamicJsonDocument& loraDoc, uint8_t srcNode) {
    const char* type = loraDoc["type"] | "";
    int vId          = loraDoc["VId"]  | -1;
    uint32_t replyTo = loraDoc["replyTo"].as<uint32_t>();

    if (vId < 0 || vId > MAX_VALVES) {
        Serial.printf("⏭ %s: bad/missing VId — dropping\n", type);
        return;
    }

    MeshTxn& x = meshTxn;
    MeshJob& j = x.job;

    if (strcmp(type, "ack") == 0) {
        if (vId < 1) {
            Serial.println("⏭ ack: VId:0 is reserved for motor OTA only — dropping");
            return;
        }
        bool targeted = (j.vId == vId);
        if (!x.active || j.kind != MK_CMD || !targeted || j.msgId != replyTo) {
            Serial.printf("⏭ Stale/duplicate ACK VId:%d (no matching command in flight)\n", vId);
            return;
        }

        if      (x.attempt == 1) diag.cmdAckAttempt1++;
        else if (x.attempt == 2) diag.cmdAckAttempt2++;
        else                     diag.cmdAckAttempt3++;
        clearError();

        char result[22];
        snprintf(result, sizeof(result), "V%d ACK %u/%d", vId, x.attempt, MESH_ATTEMPTS);
        setRetryResult(result);

        StaticJsonDocument<448> mqttDoc;
        mqttDoc["type"]   = "relay_ack";
        mqttDoc["UId"]    = DEVICE_ID;
        mqttDoc["VId"]    = vId;
        mqttDoc["device"] = loraDoc["from"];

        const char* rawStatus = loraDoc["status"] | "";
        mqttDoc["status"]   = rawStatus;
        char actuator[12];
        snprintf(actuator, sizeof(actuator), "Valve %s", j.valve);
        mqttDoc["actuator"] = (const char*)actuator;
        mqttDoc["state"]    = strcasestr(rawStatus, "rejected") ? "rejected" : j.cmd;
        if (loraDoc.containsKey("FId")) mqttDoc["FId"] = loraDoc["FId"];
        if (loraDoc.containsKey("BId")) mqttDoc["BId"] = loraDoc["BId"];

        if (loraDoc.containsKey("bat")) mqttDoc["bat"] = loraDoc["bat"];
        if (loraDoc.containsKey("bv"))  mqttDoc["bv"]  = loraDoc["bv"];
        if (loraDoc.containsKey("ib"))  mqttDoc["ib"]  = loraDoc["ib"];
        if (loraDoc.containsKey("cs"))  mqttDoc["cs"]  = loraDoc["cs"];

        Serial.printf("✅ ACK matched — VId:%d msgId:%lu attempt:%u/%d\n",
                      vId, (unsigned long)replyTo, x.attempt, MESH_ATTEMPTS);
        if (!loraDoc.containsKey("bv"))
            Serial.printf("⚠️ VId:%d sent no battery readings — check its INA219\n", vId);
        queueMqttDoc(publish_topic, mqttDoc, "relay_ack");

        meshFinish();
        return;
    }

    if (strcmp(type, "ota_ack") == 0) {
        const char* status = loraDoc["status"] | "ok";
        bool ok = (strcasecmp(status, "fail") != 0);
        const char* detail = loraDoc["detail"] | "";

        bool matches = x.active && j.kind == MK_OTA && j.msgId == replyTo &&
                       ((vId == 0 && j.motorMesh) || (vId >= 1 && !j.motorMesh && j.vId == vId));
        if (!matches) {
            if (!ok) {
                Serial.printf("⚠️ Late OTA failure from VId:%d — %s\n", vId, detail);
                publishOtaAck(false, DEVICE_ID, vId == 0 ? "motor node" : "valve node", detail);
                setRetryResult("OTA FAILED");
            } else {
                Serial.printf("⏭ Stale/duplicate OTA-ACK VId:%d\n", vId);
            }
            return;
        }

        Serial.printf("✅ OTA-ACK matched — VId:%d status:%s %s\n", vId, status, detail);
        publishOtaAck(ok, j.deviceId, j.nodeType, detail);
        char result[22];
        if (j.motorMesh) snprintf(result, sizeof(result), ok ? "MOTOR OTA OK" : "MOTOR OTA FAIL");
        else             snprintf(result, sizeof(result), ok ? "OTA%d OK" : "OTA%d FAIL", vId);
        setRetryResult(result);
        meshFinish();
        return;
    }
}

// =============================================================================
//  SECTION 24 — POWER HANDLER  (unchanged)
// =============================================================================

void handleLoRaPower(DynamicJsonDocument& loraDoc) {
    StaticJsonDocument<256> mqttDoc;
    mqttDoc["type"]   = "power";
    mqttDoc["UId"]    = DEVICE_ID;
    mqttDoc["device"] = loraDoc["from"] | "";

    if (loraDoc["V"].is<float>()) mqttDoc["V"] = loraDoc["V"].as<float>();
    else                          mqttDoc["V"] = loraDoc["V"] | "0";
    if (loraDoc["I"].is<float>()) mqttDoc["I"] = loraDoc["I"].as<float>();
    else                          mqttDoc["I"] = loraDoc["I"] | "0";
    if (loraDoc["P"].is<float>()) mqttDoc["P"] = loraDoc["P"].as<float>();
    else                          mqttDoc["P"] = loraDoc["P"] | "0";

    queueMqttDoc(publish_power_topic, mqttDoc, "power");
}

// =============================================================================
//  SECTION 25 — PACKET PROCESSING
// =============================================================================

// Link ACKs use meshTxQueue: the LoRa task keeps servicing it while a
// valve-mesh transaction is active.
void sendGatewayLinkAck(uint8_t dest, uint32_t packetId) {
    StaticJsonDocument<96> d;
    d["type"]="link_ack"; d["UId"]=DEVICE_ID; d["ackTo"]=packetId;
    LoRaTxPacket tx;
    tx.dest=dest; tx.src=NODE3_ID;
    tx.len=(uint16_t)serializeJson(d,(char*)tx.buf,sizeof(tx.buf));
    if (tx.len && xQueueSend(meshTxQueue,&tx,0)!=pdTRUE)
        Serial.println("[MESH] Could not queue gateway hop ACK");
}

void processRxPacket(LoRaRxPacket& pkt) {
    String payload((char*)pkt.buf, pkt.len);
    payload.trim();

    int js = payload.indexOf('{');
    if (js < 0 || !payload.endsWith("}")) {
        diag.rxDroppedJson++;
        setError(ERR_INVALID_PKT);
        Serial.printf("❌ Invalid packet from 0x%02X\n", pkt.src);
        return;
    }
    if (js > 0) payload = payload.substring(js);

    DynamicJsonDocument doc(512);
    if (deserializeJson(doc, payload) != DeserializationError::Ok) {
        diag.rxDroppedJson++;
        setError(ERR_JSON_PARSE);
        Serial.printf("❌ JSON parse fail src:0x%02X\n", pkt.src);
        return;
    }

    const char* type = doc["type"] | "";

    if (strcmp(type,"route_adv")==0) {
        handleRouteAdvertisement(doc,pkt.rssi);
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        return;
    }
    if (strcmp(type,"link_ack")==0) {
        uint32_t ackTo=doc["ackTo"]|0;
        bool expectedSource = meshTxn.active && !meshTxn.job.motorMesh &&
                              pkt.src == meshTxn.lastPkt.dest;
        if (meshTxn.active && ackTo==meshTxn.job.msgId &&
            (meshTxn.job.motorMesh || expectedSource)) {
            meshTxn.hopAcked=true;
            Serial.printf("[MESH] First-hop ACK received for msgId:%lu\n",(unsigned long)ackTo);
        }
        return;
    }

    // Our own commands / OTA relayed back by the valve nodes — nothing to do.
    if (strcmp(type, "command_broadcast") == 0 || strcmp(type, "ota") == 0) return;

    Serial.printf("\n📥 LoRa 0x%02X→0x%02X  RSSI:%d  SNR:%.1f\n",
                  pkt.src, pkt.dest, pkt.rssi, pkt.snr);
    Serial.printf("   Payload: %s\n", payload.c_str());

    if (strcmp(type, "ack") == 0) {
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        if (doc.containsKey("VId")) handleMeshAck(doc, pkt.src);
        else                        handleLoRaAck(doc, pkt.src);
    }
    else if (strcmp(type, "ota_ack") == 0) {
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        if (doc.containsKey("VId")) handleMeshAck(doc, pkt.src);
        else Serial.println("⏭ ota_ack without VId — ignoring");
    }
    else if (strcmp(type, "power") == 0) {
        handleLoRaPower(doc);
    }
    else {
        Serial.printf("⏭ Unhandled LoRa type: '%s'\n", type);
    }
}

// =============================================================================
//  SECTION 26 — APP TASK  (Core 1, pri 2)
// =============================================================================

void appTask(void* param) {
    static uint32_t lastDiag = 0;

    for (;;) {
        LoRaRxPacket pkt;
        while (xQueueReceive(rxQueue, &pkt, 0) == pdTRUE) processRxPacket(pkt);

        uint32_t now = millis();
        static uint32_t lastBeaconMs = 0;
        if (!meshBusy && now - lastBeaconMs >= BEACON_MS) { lastBeaconMs = now; sendGatewayBeacon(); }

        meshTick();

        {
            PendingCmd& p = pendingCmd[PENDING_MOTOR_IDX];
            if (p.active && now >= p.nextRetryMs) {
                if (p.retryCount < CMD_MAX_RETRIES) {
                    p.retryCount++;
                    diag.cmdRetries++;
                    Serial.printf("\n🔁 [Attempt %d/3] Retry → node:0x%02X  dev:%s  act:%s\n",
                                  p.retryCount + 1, p.destNode, p.deviceId, p.actuator);
                    enqueueTxLo(p.destNode, NODE3_ID, (const uint8_t*)p.payload, p.payloadLen);
                    p.nextRetryMs = now + CMD_RETRY_MS;
                } else {
                    Serial.printf("\n❌ All 3 attempts exhausted for %s (%s)\n",
                                  p.deviceId, p.actuator);
                    publishNoAck(PENDING_MOTOR_IDX);
                }
            }
        }

        if (now - lastDiag >= 5UL * 60 * 1000) {
            lastDiag = now;
            printDiagnostics();
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// =============================================================================
//  SECTION 27 — RADIO REINIT
// =============================================================================

void reinitLoRaRadio() {
    LoRa.end();
    pinMode(LORA_RST, OUTPUT);
    digitalWrite(LORA_RST, LOW);  delay(10);
    digitalWrite(LORA_RST, HIGH); delay(10);
    if (!LoRa.begin(LORA_FREQ)) {
        Serial.println("❌ LoRa reinit failed");
        dState.loraActive = false;
        return;
    }
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNCWORD);
    LoRa.setPreambleLength(LORA_PREAMBLE);
    LoRa.setTxPower(LORA_TXPOWER, PA_OUTPUT_PA_BOOST_PIN);
    LoRa.enableCrc();
    LoRa.receive();
    dState.loraActive = true;
    Serial.println("✅ LoRa reinitialised — radio in RX mode");
}

// =============================================================================
//  SECTION 28 — OLED
// =============================================================================

int rssiToLoRaBars(int rssi) {
    if (rssi >= -60)  return 4;
    if (rssi >= -75)  return 3;
    if (rssi >= -90)  return 2;
    if (rssi >= -105) return 1;
    return 0;
}

int csqToGsmBars(int csq) {
    if (csq == 99 || csq <= 0) return 0;
    if (csq >= 20) return 4;
    if (csq >= 15) return 3;
    if (csq >= 10) return 2;
    if (csq >=  5) return 1;
    return 0;
}

void oledDrawSignalBars(int x, int y, int barsFilled, int maxBars = 4) {
    const int barW = 4;
    const int gap  = 2;
    const int maxH = 14;
    for (int i = 0; i < maxBars; i++) {
        int h  = 3 + (i * (maxH - 3)) / (maxBars - 1);
        int bx = x + i * (barW + gap);
        int by = y + (maxH - h);
        if (i < barsFilled) display.fillRect(bx, by, barW, h, SSD1306_WHITE);
        else                display.drawRect(bx, by, barW, h, SSD1306_WHITE);
    }
}

void buildRetryLine(char* line, size_t size) {
    uint32_t now = millis();
    unsigned waiting = (unsigned)uxQueueMessagesWaiting(meshJobQueue);

    if (meshTxn.active) {
        const MeshJob& j = meshTxn.job;
        int32_t left = (int32_t)(meshTxn.deadline - now);
        long secs = left <= 0 ? 0 : (left + 999) / 1000;
        char who[8];
        if (j.motorMesh)           snprintf(who, sizeof(who), "MOTA");
        else if (j.kind == MK_OTA) snprintf(who, sizeof(who), "OTA%u", j.vId);
        else                       snprintf(who, sizeof(who), "V%u", j.vId);
        int n = snprintf(line, size, "%s TRY %u/%d %lds", who, meshTxn.attempt, MESH_ATTEMPTS, secs);
        if (waiting && n > 0 && (size_t)n < size) snprintf(line + n, size - n, " +%u", waiting);
        return;
    }
    if (waiting) {
        snprintf(line, size, "MESH WAIT +%u", waiting);
        return;
    }
    const PendingCmd& mp = pendingCmd[PENDING_MOTOR_IDX];
    if (mp.active) {
        int32_t left = (int32_t)(mp.nextRetryMs - now);
        snprintf(line, size, "MOTOR TRY %u/%d %lds", mp.retryCount + 1, CMD_MAX_RETRIES + 1,
                 left <= 0 ? 0L : (long)((left + 999) / 1000));
        return;
    }
    if (retryResult[0] && (int32_t)(retryResultUntil - now) > 0) {
        strlcpy(line, retryResult, size);
        return;
    }
    strlcpy(line, "RETRY:--", size);
}

void oledRender() {
    if (!oledOK) return;

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    display.print("LoRa");
    oledDrawSignalBars(28, 0, rssiToLoRaBars(dState.loraRSSI));

    display.setCursor(72, 0);
    display.print("GSM");
    oledDrawSignalBars(96, 0, csqToGsmBars(dState.gsmRSSI));

    display.setCursor(0, 16);
    display.print("LORA:");
    display.print(dState.loraActive ? "OK" : "FAIL");
    display.setCursor(64, 16);
    display.print("MQTT:");
    display.print(dState.mqttOnline ? "OK" : "--");

    display.setCursor(0, 28);
    display.print("CMD:");
    display.print((const char*)dState.lastCmd);

    char retryLine[22];
    buildRetryLine(retryLine, sizeof(retryLine));
    display.setCursor(0, 40);
    display.print(retryLine);

    display.setCursor(0, 52);
    display.print("ERR:");
    uint16_t err = dState.errorCode;
    if (err == ERR_NONE) display.print("--");
    else                 display.print(err);

    display.setCursor(80, 52);
    char rssiBuf[12];
    snprintf(rssiBuf, sizeof(rssiBuf), "%ddBm", dState.loraRSSI);
    display.print(rssiBuf);

    display.display();
}

void displayTask(void* param) {
    for (;;) {
        oledRender();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// =============================================================================
//  SECTION 29 — DIAGNOSTICS
// =============================================================================

void printDiagnostics() {
    Serial.println("\n══════════ GATEWAY v8.1 (LTE, hybrid unicast mesh) DIAGNOSTICS ══════════");
    Serial.printf("  LoRa RX total:     %lu\n", diag.rxTotal);
    Serial.printf("  RX dest drops:     %lu\n", diag.rxDroppedDest);
    Serial.printf("  RX JSON drops:     %lu\n", diag.rxDroppedJson);
    Serial.printf("  LoRa TX sent:      %lu\n", diag.txSent);
    Serial.printf("  LoRa TX failed:    %lu\n", diag.txFailed);
    Serial.printf("  LoRa CRC errors:   %lu\n", (unsigned long)LoRa.crcErrors());
    Serial.printf("  LBT deferrals:     %lu\n", diag.lbtDeferrals);
    Serial.printf("  TX queue full:     %lu\n", diag.txQueueFull);
    Serial.printf("  Retries:           %lu\n", diag.cmdRetries);
    Serial.printf("  ACK attempt 1/2/3: %lu / %lu / %lu\n",
                  diag.cmdAckAttempt1, diag.cmdAckAttempt2, diag.cmdAckAttempt3);
    Serial.printf("  No-ack:            %lu\n", diag.cmdNoAck);
    Serial.printf("  Mesh jobs waiting: %u/%d (dropped %lu)\n",
                  (unsigned)uxQueueMessagesWaiting(meshJobQueue), MESH_JOB_QUEUE_DEPTH,
                  diag.meshJobsDropped);
    Serial.printf("  App repeats ignored: %lu\n", diag.meshRepeatsIgnored);
    Serial.printf("  Route timeout (1 hop): %lu ms\n", (unsigned long)routeTimeoutMs(1));
    Serial.printf("  MQTT pub OK/fail:  %lu / %lu\n", diag.mqttPubOk, diag.mqttPubFail);
    Serial.printf("  MQTT reconnects:   %lu\n", diag.mqttReconnects);
    Serial.printf("  LTE watchdogs:     %lu\n", diag.lteWatchdogFires);
    Serial.printf("  Radio reinits:     %lu\n", diag.radioReinits);
    Serial.printf("  LoRa RSSI:         %d dBm\n", dState.loraRSSI);
    Serial.printf("  GSM CSQ:           %d\n", dState.gsmRSSI);
    Serial.printf("  Free heap:         %u B\n", esp_get_free_heap_size());
    Serial.printf("  Stack HWM lora/mqtt/app/disp: %u / %u / %u / %u\n",
                  uxTaskGetStackHighWaterMark(loraTaskHandle),
                  uxTaskGetStackHighWaterMark(mqttTaskHandle),
                  uxTaskGetStackHighWaterMark(appTaskHandle),
                  uxTaskGetStackHighWaterMark(displayTaskHandle));
    if (meshTxn.active)
        Serial.printf("  ⏳ In flight: %s %s%u msgId:%lu attempt %u/%d\n",
                      meshTxn.job.kind == MK_OTA ? "OTA" : "CMD",
                      meshTxn.job.motorMesh ? "MOTOR " : "VId:", meshTxn.job.vId,
                      (unsigned long)meshTxn.job.msgId, meshTxn.attempt, MESH_ATTEMPTS);
    if (pendingCmd[PENDING_MOTOR_IDX].active)
        Serial.printf("  ⏳ Motor command: attempt %d/3\n",
                      pendingCmd[PENDING_MOTOR_IDX].retryCount + 1);
    Serial.println("═══════════════════════════════════════════════════════════\n");
}

// =============================================================================
//  SECTION 30 — SETUP
// =============================================================================

void setup() {
    SerialMon.begin(115200);
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
    delay(2000);

    Wire.begin(OLED_SDA, OLED_SCL);
    if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        oledOK = true;
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(20, 20);
        display.println("AgriInverse GW");
        display.setCursor(8, 35);
        display.println("RadioHead LTE hybrid");
        display.display();
        Serial.println("✅ OLED ready");
    } else {
        Serial.println("⚠️ OLED not found — continuing without display");
    }

    rxQueue      = xQueueCreate(RX_QUEUE_DEPTH,       sizeof(LoRaRxPacket));
    txHiQueue    = xQueueCreate(TX_HI_QUEUE_DEPTH,    sizeof(LoRaTxPacket));
    txLoQueue    = xQueueCreate(TX_LO_QUEUE_DEPTH,    sizeof(LoRaTxPacket));
    meshTxQueue  = xQueueCreate(MESH_TX_QUEUE_DEPTH,  sizeof(LoRaTxPacket));
    meshJobQueue = xQueueCreate(MESH_JOB_QUEUE_DEPTH, sizeof(MeshJob));
    mqttPubQueue = xQueueCreate(MQTT_PUB_QUEUE_DEPTH, sizeof(MqttPubReq));
    otaJobQueue  = xQueueCreate(1, sizeof(SelfOtaJob));
    jobKeyMutex  = xSemaphoreCreateMutex();
    memset(jobKeys, 0, sizeof(jobKeys));

    if (!rxQueue || !txHiQueue || !txLoQueue || !meshTxQueue || !meshJobQueue ||
        !mqttPubQueue || !otaJobQueue || !jobKeyMutex) {
        Serial.println("❌ Queue creation failed — halting");
        while (true) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
#if !MOTOR_USES_RADIOHEAD
    LoRa.addRawAddress(NODE6_ID);       // motor node: Arduino-LoRa, no RadioHead header
    LoRa.addRawAddress(BROADCAST_ID);   // motor OTA (0xD1)
#endif
    if (!LoRa.begin(LORA_FREQ)) {
        Serial.println("❌ LoRa init failed — halting");
        while (true) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNCWORD);
    LoRa.setPreambleLength(LORA_PREAMBLE);
    LoRa.setTxPower(LORA_TXPOWER, PA_OUTPUT_PA_BOOST_PIN);
    LoRa.enableCrc();
    Serial.println("✅ LoRa ready — SF7/BW125/CR5/0xAB");

    xTaskCreatePinnedToCore(loraTask,    "LoRa",    6144,  NULL, 3, &loraTaskHandle,    0);
    xTaskCreatePinnedToCore(mqttTask,    "MQTT",    12288, NULL, 3, &mqttTaskHandle,    1);
    xTaskCreatePinnedToCore(appTask,     "App",     8192,  NULL, 2, &appTaskHandle,     1);
    xTaskCreatePinnedToCore(displayTask, "Display", 4096,  NULL, 1, &displayTaskHandle, 1);
    xTaskCreatePinnedToCore(otaTask,     "OTA",     8192,  NULL, 1, &otaTaskHandle,     1);

    Serial.println("✅ AgriInverse RadioHead gateway (LTE, unicast mesh) started");
    vTaskSuspend(NULL);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
