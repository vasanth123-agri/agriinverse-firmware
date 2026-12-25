// =============================================================================
//  AgriInverse — ESP32 LoRa/LTE Gateway  v10.1-GSM
//  (STATIC routes from StaticRoutes.h, SF9, AWS over the A7670 LTE modem)
//
//  GSM BUILD — same mesh, same LoRa packets and same AWS messages as v10.1-WiFi.
//  Only the link to AWS is different:
//   - MQTT runs over the A7670 modem (TinyGSM fork with modem.mqtt_connect /
//     mqtt_publish / mqtt_handle — the same library as gateway v5.3 / v6.2).
//   - Modem: UART RX 16 / TX 17, PWKEY 4. LTE only, APN in SECTION 3.
//   - mqtt_begin -> certificates -> connect (mqtt_begin clears the certificates),
//     keepalive 120 s, MQTT service restarted before every reconnect (no stuck session).
//   - LTE watchdog: no MQTT for 10 min -> modem restart; 20 min -> gateway restart.
//   - Gateway self-OTA: joins wifi_ssid / wifi_pass from the OTA payload, downloads,
//     reboots. MQTT stays up over LTE meanwhile. Valve/motor OTA unchanged.
//   - No web Serial Monitor / browser upload page (there is no LAN to reach it).
//     The bench console (cmd / motor / json / routes) works on the USB Serial Monitor.
//   - OLED row 0 shows GSM signal bars; MQTT:OK / MQTT:-- / MQTT:NOLTE.
//   - Partition scheme: "Minimal SPIFFS (1.9MB APP with OTA)".
//
//  v10.1 MESH FIXES (with valve node v7.1)
//   1. Every attempt carries "a":<attempt>: a retry is never mistaken for a duplicate
//      copy by the nodes' new duplicate filter (node v7.1 stops resent copies multiplying).
//   2. Random 60–360 ms clear-channel wait before every mesh send (no collisions with
//      nodes that waited for the same busy channel).
//   3. StaticRoutes.h from the farm KML: V1 at its real position (3 hops via V16), V7 at
//      1 hop and the south trunk through V7 (GW link 100 m instead of V8's 128 m).
//   4. (kept) a failed direct link is not repeated: the next attempt goes via a relay.
//   5. A node reported dead (by a relay, an ack's "x" or a hello) is avoided for 45 min,
//      so the next command does not pay the failover time again.
//   6. Commands no longer wait behind an unreachable valve: after a failed attempt the
//      job is PARKED and other queued commands go first; it resumes when the queue is
//      empty or after PARK_MAX_MS. A valve that just failed all attempts gets only one
//      attempt per new command until it is heard again (hello / ack).
//
//  Works with valve node v7.0/v7.1 ONLY (flash the gateway and all valve nodes together,
//  with the SAME StaticRoutes.h next to this file and next to the node sketch).
//  NOT tested on hardware.
//
//  v10.0 CHANGES — STATIC ROUTING
//   1. Routes come from StaticRoutes.h: every valve has a parent and 2 backups.
//      Neighbour reports, the neighbour map and gateway beacons are removed.
//   2. Attempt 1 of every valve command goes along the PARENT CHAIN
//      (e.g. V14: GW>8>9>11>13>14). The ack comes back over the same nodes.
//   3. Relays re-route around a dead hop themselves (node v7.0) and the ack tells the
//      gateway which nodes failed ("x"); those are avoided for SUSPECT_MS (15 min).
//   4. If a relay finds no way on, it sends a route-fail notice: the gateway starts the
//      next attempt AT ONCE on a route that avoids the failed nodes.
//   5. Valve commands: up to MESH_ATTEMPTS (3) attempts with the SAME msgId, each on a
//      different route where possible. Safe: the valve pulses once per msgId and answers
//      a repeat with the result of the first. OTA jobs are still sent once.
//   6. Node hellos (every 30 min): alive, firmware, battery — shown in the diagnostics
//      table together with the static routes.
//   7. The gateway's own first hop is resent up to 2x without a link-ACK; still silent
//      -> that node is suspect and the next attempt starts at once on a backup route.
//
//  v9.2 FIXES (from a hardware log: command delivered, result thrown away as "stale")
//   1. Gateway link-ACKs go to the FRONT of the TX queue, so they never collide with
//      the node's link-ACK for a command that was waiting for a clear channel.
//   2. A missing first-hop link-ACK no longer ends the job: the gateway keeps waiting
//      for the result. The result wait starts when the command LEAVES the radio and
//      is at least 30 s (per hop 4 s).
//   3. A result that arrives after the job ended is still published as relay_ack
//      (up to 5 min later).
//   4. Links weaker than -122 dBm are never used for routes.
//   5. A first hop is penalised only when the command really failed.
//
//  v9.1 CHANGE — every command from AWS is sent ONCE by the gateway:
//   no second/third attempt, no first-hop link retry, no switch to another route,
//   motor commands not resent (CMD_MAX_RETRIES 0). The gateway still waits for the
//   result and publishes relay_ack when it comes; a missing result is only logged.
//   Relay nodes still retry their own hop (valve node LINK_RETRIES) — that is the
//   node forwarding, not the gateway resending.
//   The route is still designed from the neighbour map; a first hop that did not
//   answer is avoided by later commands for 10 min.
//
//  v9.0 CHANGES
//   1. SF9 (was SF7), with timeouts for the ~3x longer airtime: first-hop ACK 2 s,
//      per-hop budget 2.5 s, minimum job timeout 20 s, listen-before-talk limit 2.5 s.
//      THE MOTOR NODE MUST ALSO BE SET TO SF9, or the gateway cannot reach it.
//   2. Static routes REMOVED. Each valve node reports its (max 3) neighbours with RSSI
//      ({"type":"nbr",...}); the gateway keeps this map and computes every command
//      route itself (shortest path, weak links penalised). See SECTION 17b.
//      ({"t":"n",...} compact report; the "UId" check uses "u")
//      Alternatives: a dead first hop is avoided at once; after a timeout the relays of
//      the failed path are avoided; if the node is not on the map, direct [VId] is tried.
//   3. no_ack is NO LONGER published to AWS (valve and motor). It is still logged and
//      shown on the OLED. ota_no_ack is still published.
//   4. Valve LoRa OTA jobs wait OTA_EXTRA_MS (3 min) longer for the node's result.
//   5. Fixes: IDs above 2^31 read correctly; stored commands are parsed read-only,
//      so retries 2 and 3 are no longer corrupted (ArduinoJson 6).
//   6. Map printed with the diagnostics every 5 min and whenever a node's neighbours change.
//
//  ---- earlier notes (v8.3) ----
//  NOT compiled/tested on hardware.
//
//  HOW TO UPDATE THIS GATEWAY
//   (GSM build) AWS IoT, topic OTA/mode — the gateway joins this WiFi only for the download:
//      { "UId":"<DEVICE_ID>", "device":"VMC gateway", "url":"https://.../gw.bin",
//        "wifi_ssid":"farm-ap", "wifi_pass":"secret" }
//      Works with S3, raw GitHub and GitHub release links (redirects OK).
//   Or USB. Live log: USB Serial Monitor 115200 (no web log page in the GSM build).
//
//  v8.3 CHANGES (flash the gateway together with the valve nodes v5.0)
//   1. Receives the compact v5.0 packets:
//        ack      {"t":"a","u":"66","v":10,"m":<id>,"r":<cmd msgId>,"s":<code>,"b":<bat%>,"p":[..],"i":0}
//        ota_ack  {"t":"o", same keys, no "b"}       link_ack {"t":"k","u":"66","k":<id>}
//      They are translated back to the long names, so the AWS messages are
//      UNCHANGED: relay_ack still carries device, status text, actuator, state,
//      FId, BId and bat. The status text is rebuilt from the result code "s";
//      FId/BId come from the gateway's own job (the node no longer sends them).
//      bv / ib / cs are no longer sent by v5.0 nodes, so they are left out.
//   2. Gateway link-ACKs are sent in the compact form (33 B instead of 49 B).
//   3. Valve addresses 1..16 (MAX_VALVES 16; VIds mask widened to 32 bits).
//   4. ROUTE_STALE_MS 30 min and BEACON_MS 30 s, as the valve node requires
//      (nodes advertise every 10 min; 60 s made every learned route stale).
//   5. Self-OTA works with GitHub release links (redirect resolved on a fresh
//      connection; fixes "-2 send header failed").
//   6. Own download+flash replaces httpUpdate (fixes "-106 Verify Bin Header
//      Failed" on valid files over HTTPS); prints size, first bytes, progress.
//   7. More free RAM (v8.2 ran with ~12 KB free and ran out during OTA):
//      smaller queues, MQTT/display stacks, 8 KB web log, no String copy on /log.
//   8. Browser firmware upload page /update (WebSerialMonitor.h).
//   9. relay_ack "device" is "VId<n>" (e.g. "VId1") instead of "DId<n>".
//
//  (hybrid unicast mesh + listen-before-talk)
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
//   7. WiFi: PubSubClient publishes QoS 0 only; subscriptions use QoS 1.
//   8. Persistent MQTT session (cleanSession = false): commands sent while the
//      gateway is offline are queued by AWS and delivered when it reconnects.
//
//  ADDRESSING: every LoRa packet is [dest][src][JSON] and dest is always ONE
//  address — valve 1..15 or gateway 0xBB. Nothing is broadcast to the valves.
//  (Only motor OTA still uses 0xD1, because the motor firmware is unchanged.)
//
//  ROUTING PER COMMAND (one job at a time) — see SECTION 17b
//    best path on the neighbour map, sent ONCE. No result -> logged, not published.
//
//  MULTI-TARGET:  MQTT "device/cmd" may carry  "VIds":[1,3,7]  instead of "VId".
//  It is split into one independent routed job per valve; each publishes its
//  own relay_ack (failures are only logged).
//
//  COLLISION AVOIDANCE: listen-before-talk on every gateway TX (non-blocking,
//  RSSI based); one transaction at a time.
//
//  MQTT/AWS messages: relay_ack, ota_ack, ota_no_ack, power (format unchanged).
//  no_ack is no longer published (v9.0).
//
//  NETWORK: A7670 LTE modem, MQTT in the modem (see GSM BUILD notes at the top).
//
//  Required library: the TinyGSM fork with A7670 MQTT (as gateway v5.3). No PubSubClient.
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
#define SerialAT        Serial1
#define TINY_GSM_YIELD_MS 2       // AT waits sleep 2 ms: idle tasks run (30 s task watchdog)
#define GSM_PIN         ""
#include <TinyGsmClient.h>

#include <ArduinoJson.h>
#include <SPI.h>
#include "AgriLoRaRadio.h"     // v2 polling driver (replaces RadioHeadCompat.h), no interrupts
#include "StaticRoutes.h"      // THE static route table — same file in the valve-node sketch
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>               // gateway self-OTA only (wifi_ssid / wifi_pass from the OTA payload)
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "certificate.h"
#include "privatekey.h"
#include "root_ca.h"
// GSM build: no web Serial Monitor (no LAN). The bench console reads the USB port.
static auto& HwSerial = Serial;

// =============================================================================
//  SECTION 1 — IDENTITY & PINS
// =============================================================================

#define DEVICE_ID    "74"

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

const char apn[]      = "iot.com";     // SIM operator APN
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

#define MQTT_KEEPALIVE_S    120
#define MQTT_SUB_QOS        1        // subscribe QoS 1 (duplicate filter handles repeats); publish QoS 0
#define LTE_WATCHDOG_MS     (10UL * 60 * 1000)   // no MQTT this long -> restart the modem
#define NO_MQTT_RESTART_MS  (20UL * 60 * 1000)   // still none -> restart the gateway
#define NET_WAIT_MS         90000UL              // network registration before a modem restart
#define SELF_OTA_WIFI_MS    20000UL              // gateway OTA: time to join the payload's WiFi

// =============================================================================
//  SECTION 4 — LoRa RF + MESH PARAMETERS  (must match valve node v6.0 Config.h)
// =============================================================================

#define LORA_SF        9        // was 7 — valve nodes AND the motor node must use the same
#define LORA_BW        125E3
#define LORA_CR        5
#define LORA_SYNCWORD  0xAB
#define LORA_TXPOWER   20
#define LORA_PREAMBLE  8
#define LORA_MAX_BODY  249
#define RELAY_HEADROOM 16

#define BROADCAST_ID    0xD1     // MOTOR OTA ONLY (motor firmware unchanged). Valve traffic is always unicast
#define MAX_VALVES      16       // valve node MAX_VALVE_ID
#define MOTOR_MESH_VID  0

// Hop budget put in every routed command (same field as before).
#define MESH_HOP_COUNT  15

#define MESH_ATTEMPTS        3       // valve command: up to 3 attempts, same msgId, different routes
#define OTA_ATTEMPTS         1       // valve LoRa OTA: sent once (a repeat could start a 2nd download)
#define NODE_WORK_MS         900     // safe delay + pulse + tail + battery read
#define MESH_MARGIN_MS       2000
#define MESH_MIN_TIMEOUT_MS  30000   // SF9, single send: counted from when the command LEFT the radio
#define MESH_GUARD_MS        1500    // quiet time between jobs
#define OTA_EXTRA_MS         180000UL // valve LoRa OTA: node downloads over WiFi before it answers

// ---- Routing (SF9 timing: a 250 B packet is ~1.1 s on air) ----
#define MOTOR_OTA_TIMEOUT_MS 20000UL // motor OTA is fire-and-wait on a fixed address
#define HOP_BUDGET_MS        4000    // per-hop time budget incl. relay queueing + LBT (was 1200 at SF7)
#define HOP_FAIL_RECOVERY_MS 12000   // a relay's 3 link retries + back-off before it re-routes (v10)
#define HOP_ACK_MS           2000    // wait for first-hop link-ACK after the packet left the radio (was 1200)
#define GW_HOP_RETRIES       2       // v10: first hop resent up to 2x (same packet) if it gives no link-ACK

// ---- Neighbour map (SECTION 17b) ----
#define SUSPECT_MS           2700000UL // a node reported dead is avoided for 45 min (> 30-min hello)
#define PARK_SLOTS           4        // v10.1: jobs waiting for their next attempt
#define PARK_MAX_MS          20000UL  //        a parked job resumes at the latest after this
#define UNREACHABLE_MS       600000UL //        after all attempts failed: 1 attempt per command for 10 min
#define LBT_HOLD_MIN_MS      60       //        random clear-channel wait before a mesh send
#define LBT_HOLD_MAX_MS      360
#define GW_WDT_TIMEOUT_S     30       // v10.1: task watchdog raised from the ESP32 default (5 s):
                                      //        TLS connects / Wi-Fi joins can block a task for >5 s
#define REPAIRS_BUDGETED     2        // relay re-routes allowed for in the result wait

// ---- Listen-before-talk (gateway TX) ----
#define CH_BUSY_RSSI_DBM     -100    // RSSI above this = channel busy (tune to your noise floor)
#define LBT_MAX_WAIT_MS      2500    // was 1500

// =============================================================================
//  SECTION 5 — QUEUE DEPTHS & TIMEOUTS
// =============================================================================

#define RX_QUEUE_DEPTH       8        // was 16: RAM for OTA (each ~270 B)
#define TX_HI_QUEUE_DEPTH    8
#define TX_LO_QUEUE_DEPTH    8        // was 16
#define MESH_TX_QUEUE_DEPTH  8
#define MESH_JOB_QUEUE_DEPTH 16       // was 24 (each ~400 B); 16 still fits "VIds":[1..16]
#define MQTT_PUB_QUEUE_DEPTH 8

#define MQTT_RETRY_MIN_MS   10000UL
#define MQTT_RETRY_MAX_MS   60000UL
#define LORA_WATCHDOG_MS    (5UL * 60 * 1000)

#define CMD_MAX_RETRIES  0          // motor: sent ONCE, no resend (v9.1)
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
    bool     track = false;   // true = the routed command: its TX-done time starts the first-hop timer
    bool     noLbt = false;   // true = link-ACK: sent at once, the sender is waiting for it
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
    char     fid[32];        // FId / BId of the command: v5.0 acks no longer carry them
    char     bid[32];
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
    uint32_t timeoutMs = 0;              // result wait, started when the command leaves the radio
    bool     deadlineAnchored = false;
    bool     hopAcked = false;
    bool     hopSilent = false;          // first hop never link-ACKed
    uint8_t  hopRetries = 0;
    uint32_t hopAckDeadline = 0;
    uint32_t banMask  = 0;               // relays to avoid in the next attempt (bit per VId)
    bool     routeFailed = false;        // a relay sent a route-fail notice for this attempt
    bool     directFailed = false;       // the direct GW->valve link failed: next attempt via a relay
    uint8_t  maxAtt = MESH_ATTEMPTS;     // attempts for this job (1 for a valve known unreachable)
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
    bool     lteOnline    = false;   // registered + data (GPRS/LTE) up
    int      loraRSSI     = -120;
    int      gsmCSQ       = 99;      // modem CSQ 0..31, 99 = not known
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

static uint32_t gatewayBeaconSeq = 0;
#define ROUTE_MAX_HOPS 15
static volatile bool meshBusy = false;   // gates fixed-address LoRa TX
static volatile uint32_t meshTxDoneMs = 0;  // when the last meshTxQueue packet left the radio
static uint32_t meshNextFree  = 0;

// =============================================================================
//  SECTION 9b — NODE STATE  (static routes, SECTION 17b)
// =============================================================================

#if SR_MAX_ID != MAX_VALVES
#error "StaticRoutes.h SR_MAX_ID must equal MAX_VALVES"
#endif

struct NodeState {
    uint32_t helloAt;              // last hello (0 = none since gateway boot)
    char     fw[8];
    int8_t   bat;
    uint32_t okAt;                 // last time it carried or answered a packet that arrived
    uint32_t suspectUntil;         // reported dead by a relay / silent first hop: avoid until then
    uint8_t  lastLen;              // last route that delivered a result to it
    uint8_t  lastPath[SR_MAXLEN];
    bool     lastViaBackup;
    uint32_t unreachableUntil;     // all attempts failed recently: 1 attempt per command
};
static NodeState nodes[MAX_VALVES + 1];               // index = VId
static volatile int16_t  gwHeardRssi[MAX_VALVES + 1];  // what the gateway itself hears from each node
static volatile uint32_t gwHeardAt[MAX_VALVES + 1];
static int  srErrors = 0;
static char srErrText[240] = "";

// =============================================================================
//  SECTION 10 — SHARED STATE
// =============================================================================

static volatile bool     mqttOnline   = false;
static volatile uint32_t lastLoRaRxMs = 0;
static volatile bool     selfOtaBusy  = false;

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
//  SECTION 12 — NETWORK CLIENTS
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
void  printTopology();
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

// v10.1: a random 60–360 ms of clear channel before each send (activity restarts it),
// so the gateway does not transmit together with nodes that waited for the same channel.
static bool txAllowed() {
    static uint32_t busySince = 0, holdUntil = 0;
    static bool holdArmed = false;
    uint32_t now = millis();
    if (channelBusy()) {
        holdArmed = false;
        if (!busySince) { busySince = now ? now : 1; diag.lbtDeferrals++; return false; }
        if (now - busySince >= LBT_MAX_WAIT_MS) { busySince = 0; return true; }
        return false;
    }
    if (!holdArmed) { holdArmed = true; holdUntil = now + (uint32_t)random(LBT_HOLD_MIN_MS, LBT_HOLD_MAX_MS + 1); }
    if ((int32_t)(now - holdUntil) < 0) return false;
    holdArmed = false; busySince = 0;
    return true;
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
        // Link-ACKs go out at once (no listen-before-talk): the node waits only 1.5 s for them.
        if (haveMesh) {
            LoRaTxPacket ack;
            if (xQueuePeek(meshTxQueue, &ack, 0) == pdTRUE && ack.noLbt &&
                xQueueReceive(meshTxQueue, &ack, 0) == pdTRUE) { loraDoTx(ack); continue; }
        }
        if ((haveMesh || haveFixed) && txAllowed()) {
            LoRaTxPacket pkt;
            if (xQueueReceive(meshTxQueue, &pkt, 0) == pdTRUE) { loraDoTx(pkt); if (pkt.track) meshTxDoneMs = millis() | 1; continue; }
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

            if (rx.src >= 1 && rx.src <= MAX_VALVES) {      // the gateway hears this node directly
                gwHeardRssi[rx.src] = (int16_t)rx.rssi;
                gwHeardAt[rx.src]   = millis() | 1;
            }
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

static uint8_t maxAttempts(const MeshJob& j) { return j.kind == MK_OTA ? OTA_ATTEMPTS : MESH_ATTEMPTS; }

uint32_t routeTimeoutMs(uint8_t hops) {
    uint32_t t = 2UL * hops * HOP_BUDGET_MS + NODE_WORK_MS + REPAIRS_BUDGETED * HOP_FAIL_RECOVERY_MS + MESH_MARGIN_MS;
    return t < MESH_MIN_TIMEOUT_MS ? MESH_MIN_TIMEOUT_MS : t;
}
// ---- Repeat filter -----------------------------------------------------------
// The app resends a command every 2 min until it gets an answer. A repeat of a
// job that is still queued or in flight is ignored; the original job sends the
// one relay_ack the app is waiting for.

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

// =============================================================================
//  SECTION 17b — STATIC ROUTES  (StaticRoutes.h)
//
//  Attempt 1: the parent chain, unless one of its relays is suspect (reported dead in
//  the last SUSPECT_MS) — then the best static route around it.
//  Attempt 2/3: a route avoiding the relays of the failed attempts and suspect nodes;
//  if none exists, the bans are relaxed step by step (never "no route").
// =============================================================================

static bool nodeSuspect(uint8_t v, uint32_t now) {
    return v >= 1 && v <= MAX_VALVES && nodes[v].suspectUntil && (int32_t)(nodes[v].suspectUntil - now) > 0;
}
static uint32_t suspectMask(uint32_t now) {
    uint32_t m = 0;
    for (uint8_t v = 1; v <= MAX_VALVES; v++) if (nodeSuspect(v, now)) m |= srBit(v);
    return m;
}
static void markSuspect(uint8_t v, const char* why) {
    if (v < 1 || v > MAX_VALVES) return;
    bool was = nodeSuspect(v, millis());
    nodes[v].suspectUntil = (millis() + SUSPECT_MS) | 1;
    if (!was) Serial.printf("[ROUTE] V%u marked SUSPECT for %lu min (%s) — routes avoid it\n",
                            v, (unsigned long)(SUSPECT_MS / 60000UL), why);
}
static void markAlive(uint8_t v) {
    if (v < 1 || v > MAX_VALVES) return;
    if (nodeSuspect(v, millis())) Serial.printf("[ROUTE] V%u answers again — no longer suspect\n", v);
    nodes[v].suspectUntil = 0;
    nodes[v].unreachableUntil = 0;
    nodes[v].okAt = millis() | 1;
}
static bool pathUses(const uint8_t* path, uint8_t len, uint32_t mask) {
    for (uint8_t i = 0; i + 1 < len; i++) if (mask & srBit(path[i])) return true;   // relays only
    return false;
}
static bool sameAsParentRoute(uint8_t target, const uint8_t* path, uint8_t len) {
    uint8_t pp[SR_MAXLEN]; uint8_t pl = 0;
    return srParentPath(target, pp, pl) && pl == len && memcmp(pp, path, len) == 0;
}

static void pathToText(const uint8_t* path, uint8_t len, char* out, size_t sz) {
    srPathText(path, len, out, sz, true);
}

void printTopology() {
    uint32_t now = millis();
    Serial.println("[ROUTES] ---- static routes (StaticRoutes.h) ----");
    if (srErrors) Serial.printf("[ROUTES] !!! TABLE ERRORS (%d): %s\n", srErrors, srErrText);
    for (uint8_t i = 0; i < SR_COUNT; i++) {
        const SrEntry& e = SR_TABLE[i];
        const NodeState& n = nodes[e.vid];
        uint8_t path[SR_MAXLEN]; uint8_t len = 0; char route[64] = "BROKEN";
        if (srParentPath(e.vid, path, len)) pathToText(path, len, route, sizeof(route));
        char up[24];
        snprintf(up, sizeof(up), "%s/%u/%u", e.parent == SR_GW ? "GW" : String(e.parent).c_str(), e.backup1, e.backup2);
        char hello[24] = "no hello yet";
        if (n.helloAt) snprintf(hello, sizeof(hello), "hello %lus ago", (unsigned long)((now - n.helloAt) / 1000UL));
        char last[64] = "";
        if (n.lastLen) { pathToText(n.lastPath, n.lastLen, last, sizeof(last)); }
        Serial.printf("[ROUTES] V%-2u up %-9s normal %-22s %-16s fw %-4s bat %3d%%%s%s%s\n",
                      e.vid, up, route, hello, n.fw[0] ? n.fw : "?", n.bat,
                      nodeSuspect(e.vid, now) ? "  SUSPECT" : "",
                      n.lastViaBackup ? "  last ok via " : "", n.lastViaBackup ? last : "");
    }
}

// ---- Route choice for the attempt in flight ----
static bool selectRoute(MeshTxn& x, uint8_t* path, uint8_t& len, bool allowReuse) {
    (void)allowReuse;
    const MeshJob& j = x.job;
    uint32_t now = millis();
    uint32_t tbit = srBit(j.vId);
    uint32_t sus = suspectMask(now) & ~tbit;
    char txt[64];
    const char* why = nullptr;

    if (!srKnown(j.vId)) {
        path[0] = j.vId; len = 1;
        Serial.printf("[ROUTE] VId:%u is NOT in StaticRoutes.h — trying direct\n", j.vId);
        memcpy(x.lastPath, path, len); x.lastLen = len;
        return true;
    }

    if (x.attempt <= 1) {
        if (srParentPath(j.vId, path, len) && !pathUses(path, len, sus)) why = "parent route";
        else if (srFindPath(SR_GW, j.vId, sus, 0, path, len) >= 0)      why = "around suspect node(s)";
        else if (srParentPath(j.vId, path, len))                         why = "parent route (no way around suspects)";
    } else {
        uint32_t ban = x.banMask & ~tbit;
        uint8_t  bf  = x.directFailed ? j.vId : 0;     // direct link failed: first hop must be a relay
        if      (srFindPath(SR_GW, j.vId, ban | sus, bf, path, len) >= 0) why = "avoiding failed + suspect nodes";
        else if (srFindPath(SR_GW, j.vId, ban, bf, path, len) >= 0)       why = "avoiding failed nodes";
        else if (srFindPath(SR_GW, j.vId, sus, bf, path, len) >= 0)       why = "avoiding suspect nodes";
        else if (srFindPath(SR_GW, j.vId, 0, bf, path, len) >= 0)         why = "any other route";
        else if (srParentPath(j.vId, path, len))                           why = "parent route again";
    }
    if (!why) return false;
    pathToText(path, len, txt, sizeof(txt));
    Serial.printf("[ROUTE] VId:%u attempt %u: %s (%s, %u hops)\n", j.vId, x.attempt, txt, why, len);
    memcpy(x.lastPath, path, len); x.lastLen = len;
    return true;
}

// {"t":"h","u":"74","o":10,"m":..,"fw":"7.0","b":87,"p":[9,8,187],"i":..}
void handleHello(DynamicJsonDocument& doc, uint8_t src, int rssi) {
    if (strcmp(doc["UId"] | "", DEVICE_ID) != 0) return;
    int o = doc["o"] | 0;
    if (o < 1 || o > MAX_VALVES) return;
    NodeState& n = nodes[o];
    bool first = !n.helloAt;
    n.helloAt = millis() | 1;
    strlcpy(n.fw, doc["fw"] | "?", sizeof(n.fw));
    n.bat = (int8_t)(doc["b"] | -1);
    markAlive((uint8_t)o);
    char route[64] = ""; size_t ro = snprintf(route, sizeof(route), "V%d", o);
    for (JsonVariant v : doc["p"].as<JsonArray>()) {
        int id = v | 0;
        if (id >= 1 && id <= MAX_VALVES) markAlive((uint8_t)id);
        if (ro < sizeof(route)) ro += snprintf(route + ro, sizeof(route) - ro, ">%s", id == SR_GW ? "GW" : String(id).c_str());
    }
    for (JsonVariant v : doc["x"].as<JsonArray>()) markSuspect(v | 0, "hello re-routed around it");
    if (doc.containsKey("upd"))
        Serial.printf("🆕 V%d runs NEW firmware %s (was %s, via %s)\n", o, n.fw, doc["fwPrev"] | "?", doc["upd"] | "?");
    Serial.printf("👋 Hello V%d fw %s bat %d%% via %s (last hop 0x%02X, %d dBm)%s\n", o, n.fw, n.bat, route,
                  src, rssi, first ? " — first since gateway boot" : "");
    if (!srKnown((uint8_t)o)) Serial.printf("⚠️ V%d is not in StaticRoutes.h — commands to it go direct only\n", o);
}

// {"t":"f","u":"74","v":<target>,"r":<msgId>,"by":<relay>,"x":[dead..],"p":[..,187],"i":..}
void handleRouteFail(DynamicJsonDocument& doc, uint8_t src) {
    if (strcmp(doc["UId"] | "", DEVICE_ID) != 0) return;
    int v = doc["VId"] | 0, by = doc["by"] | 0;
    uint32_t r = doc["replyTo"] | 0u;
    char xs[40] = ""; size_t o = 0;
    uint32_t xm = 0;
    for (JsonVariant e : doc["x"].as<JsonArray>()) {
        int id = e | 0;
        if (id >= 1 && id <= MAX_VALVES && id != v) { markSuspect((uint8_t)id, "relay could not reach it"); xm |= srBit(id); }
        if (o < sizeof(xs)) o += snprintf(xs + o, sizeof(xs) - o, "%sV%d", o ? "," : "", id);
    }
    if (by >= 1 && by <= MAX_VALVES) markAlive((uint8_t)by);
    Serial.printf("🚧 Route-fail from V%d (via 0x%02X): cannot reach V%d for msgId:%lu, dead: %s\n",
                  by, src, v, (unsigned long)r, o ? xs : "-");
    MeshTxn& x = meshTxn;
    if (x.active && x.job.kind == MK_CMD && x.job.vId == v && x.job.msgId == r && !x.routeFailed) {
        x.routeFailed = true;
        x.banMask |= xm;
        x.deadline = millis();                 // next attempt now (meshTick)
        x.deadlineAnchored = true;
    }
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
        meshTxn.deadlineAnchored = true;     // fixed wait, not tied to a TX-done time
        meshTxn.deadline = millis() + MOTOR_OTA_TIMEOUT_MS;
        return;
    }

    uint8_t path[ROUTE_MAX_HOPS]; uint8_t pathLen = 0;
    if (!selectRoute(meshTxn, path, pathLen, allowReuse)) {
        Serial.printf("[ROUTE] No further route to VId:%u — waiting for the next attempt\n", j.vId);
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }

    StaticJsonDocument<1024> doc;
    // const char*: parse a COPY, so the stored job stays intact for later attempts
    if (deserializeJson(doc, (const char*)j.payload, j.payloadLen) != DeserializationError::Ok) {
        Serial.println("[MESH] Stored job JSON parse failed");
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }

    LoRaTxPacket& pkt = meshTxn.lastPkt;
    JsonArray p = doc.createNestedArray("path");
    for (uint8_t i = 0; i < pathLen; i++) p.add(path[i]);
    doc["pathIndex"] = 0;
    doc["a"] = meshTxn.attempt;              // v10.1: retry bytes differ from attempt 1 (node duplicate filter)
    pkt.dest = path[0];                      // unicast to the first hop
    if (doc.overflowed()) {
        Serial.println("[MESH] Command JSON buffer overflow — not sent");
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }

    char out[256];
    size_t n = serializeJson(doc, out, sizeof(out));
    if (n == 0 || n > LORA_MAX_BODY) {
        Serial.printf("[MESH] Packet %u B exceeds LoRa payload limit (route too long)\n", (unsigned)n);
        for (uint8_t i = 0; i + 1 < pathLen; i++) meshTxn.banMask |= srBit(path[i]);   // try a shorter one
        meshTxn.hopAcked = true; meshTxn.deadline = millis() + 1000UL;
        return;
    }
    pkt.src = NODE3_ID; pkt.len = (uint16_t)n; memcpy(pkt.buf, out, n);
    pkt.track = true;

    meshBusy = true;
    meshTxDoneMs = 0;
    meshSendLast();

    meshTxn.hopAcked = false;
    meshTxn.hopRetries = 0;
    meshTxn.hopAckDeadline = millis() + HOP_ACK_MS + LBT_MAX_WAIT_MS + 1500;   // re-armed when it leaves the radio
    uint32_t to = routeTimeoutMs(pathLen);
    if (j.kind == MK_OTA) to += OTA_EXTRA_MS;
    meshTxn.routeFailed = false;
    meshTxn.timeoutMs = to;
    meshTxn.deadlineAnchored = false;
    meshTxn.deadline = millis() + to + LBT_MAX_WAIT_MS + 2000;   // re-anchored at TX end
    Serial.printf("📡 [Attempt %u/%d] %s %s → VId:%u via 0x%02X msgId:%lu timeout:%lus\n",
                  meshTxn.attempt, meshTxn.maxAtt,
                  j.kind == MK_OTA ? "OTA" : "CMD", j.valve, j.vId, pkt.dest,
                  (unsigned long)j.msgId, (unsigned long)(to / 1000));
}

// Jobs that ended without a result. If the result still arrives (slow relays), the
// relay_ack is published then: the valve DID move, AWS must know.
#define LATE_JOBS        4
#define LATE_RESULT_MS   300000UL     // accept a late result for 5 min
struct LateJob { bool used; uint32_t at; MeshJob job; uint8_t firstHop; };
static LateJob lateJobs[LATE_JOBS];
static uint8_t lateCursor = 0;

static void rememberLateJob(const MeshJob& j, uint8_t firstHop) {
    LateJob& l = lateJobs[lateCursor];
    l.used = true; l.at = millis(); l.job = j; l.firstHop = firstHop;
    lateCursor = (lateCursor + 1) % LATE_JOBS;
}
static bool takeLateJob(uint8_t vId, uint32_t msgId, MeshJob& out, uint8_t& firstHop) {
    for (auto& l : lateJobs) {
        if (!l.used || l.job.vId != vId || l.job.msgId != msgId) continue;
        bool fresh = millis() - l.at <= LATE_RESULT_MS;
        l.used = false;
        if (!fresh) return false;
        out = l.job; firstHop = l.firstHop;
        return true;
    }
    return false;
}

// All attempts used. Logged and shown on the OLED; NOT published to AWS
// (ota_no_ack is still published for OTA jobs).
// =============================================================================
//  v10.1 — PARKED JOBS (mesh problem 6)
//  A job whose attempt failed waits here for its next attempt while other queued
//  commands go first. Its result is still accepted while parked (late-job list).
// =============================================================================
struct ParkedJob {
    bool     used;
    uint32_t since;
    MeshJob  job;
    uint8_t  attempt;          // the attempt to run next
    uint8_t  maxAtt;
    uint32_t banMask;
    bool     directFailed;
};
static ParkedJob parked[PARK_SLOTS];

static bool parkCurrent() {
    for (auto& p : parked) {
        if (p.used) continue;
        p.used = true; p.since = millis(); p.job = meshTxn.job;
        p.attempt = meshTxn.attempt + 1; p.maxAtt = meshTxn.maxAtt;
        p.banMask = meshTxn.banMask; p.directFailed = meshTxn.directFailed;
        rememberLateJob(meshTxn.job, meshTxn.lastLen ? meshTxn.lastPath[0] : 0);   // result still accepted
        Serial.printf("⏸ VId:%u attempt %u failed — parked, %u other command(s) go first\n",
                      meshTxn.job.vId, meshTxn.attempt, (unsigned)uxQueueMessagesWaiting(meshJobQueue));
        meshTxn.active = false;              // NOT meshFinish(): the job key stays claimed
        meshBusy       = false;
        meshNextFree   = millis() + MESH_GUARD_MS;
        return true;
    }
    return false;
}

// A result arrived for a parked job: forget it (it is published by the late-job path).
static void dropParked(uint8_t vId, uint32_t msgId) {
    for (auto& p : parked)
        if (p.used && p.job.vId == vId && p.job.msgId == msgId) {
            p.used = false;
            releaseJobKey(p.job);
            Serial.printf("▶ VId:%u answered while parked — done\n", vId);
        }
}

// Next parked job that should run now (queue empty, or it waited PARK_MAX_MS).
static int pickParked(bool queueEmpty) {
    int best = -1;
    for (int i = 0; i < PARK_SLOTS; i++) {
        if (!parked[i].used) continue;
        if (!queueEmpty && millis() - parked[i].since < PARK_MAX_MS) continue;
        if (best < 0 || (int32_t)(parked[i].since - parked[best].since) < 0) best = i;
    }
    return best;
}

void meshFail() {
    MeshJob& j = meshTxn.job;
    char res[22];
    if (j.kind == MK_CMD) {
        Serial.printf("❌ NO RESULT — VId:%u (%s) after %u attempt(s) on different routes (not published; "
                      "a late result is still accepted for 5 min)\n", j.vId, j.deviceId, meshTxn.attempt);
        rememberLateJob(j, meshTxn.lastLen ? meshTxn.lastPath[0] : 0);
        if (j.vId >= 1 && j.vId <= MAX_VALVES) nodes[j.vId].unreachableUntil = (millis() + UNREACHABLE_MS) | 1;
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
        bool queueEmpty = uxQueueMessagesWaiting(meshJobQueue) == 0;
        int pk = pickParked(queueEmpty);
        MeshJob job;
        if (pk >= 0) {                                   // resume a parked job
            ParkedJob& p = parked[pk];
            p.used = false;
            job = p.job;
            meshTxn.active = true;  meshTxn.job = job;
            meshTxn.attempt = p.attempt; meshTxn.maxAtt = p.maxAtt;
            meshTxn.banMask = p.banMask; meshTxn.directFailed = p.directFailed;
            diag.cmdRetries++;
            Serial.printf("▶ VId:%u resumed: attempt %u/%u on another route (same msgId:%lu)\n",
                          job.vId, p.attempt, p.maxAtt, (unsigned long)job.msgId);
        } else {
            if (xQueueReceive(meshJobQueue, &job, 0) != pdTRUE) return;
            meshTxn.active = true;  meshTxn.job = job;
            meshTxn.attempt = 1;
            meshTxn.banMask = 0; meshTxn.directFailed = false;
            meshTxn.maxAtt = maxAttempts(job);
            if (job.kind == MK_CMD && job.vId >= 1 && job.vId <= MAX_VALVES && nodes[job.vId].unreachableUntil &&
                (int32_t)(nodes[job.vId].unreachableUntil - now) > 0) {
                meshTxn.maxAtt = 1;
                Serial.printf("⚠️ VId:%u failed all attempts recently and has not been heard since — 1 attempt only\n",
                              job.vId);
            }
        }
        meshTxn.lastLen = 0;
        meshTxn.hopRetries = 0; meshTxn.hopAcked = false; meshTxn.hopSilent = false;
        meshTxn.routeFailed = false;
        meshBusy = true;

        char cmdStr[32];
        if (job.kind == MK_CMD)  snprintf(cmdStr, sizeof(cmdStr), "V%u %s %s", job.vId, job.valve, job.cmd);
        else if (job.motorMesh)  snprintf(cmdStr, sizeof(cmdStr), "Motor OTA");
        else                     snprintf(cmdStr, sizeof(cmdStr), "V%u OTA", job.vId);
        strlcpy((char*)dState.lastCmd, cmdStr, sizeof(dState.lastCmd));
        clearError();
        meshTransmit();
        return;
    }

    // A missing first-hop link-ACK is only a warning: the ACK can be lost while the
    // command itself got through (seen on hardware), so the gateway keeps waiting for
    // the node's result until the deadline. Relays re-route around dead hops themselves.
    // Both waits are counted from when the command actually left the radio.
    if (meshTxDoneMs && !meshTxn.deadlineAnchored) {
        meshTxn.deadlineAnchored = true;
        meshTxn.deadline = meshTxDoneMs + meshTxn.timeoutMs;
    }
    if (!meshTxn.hopAcked && meshTxDoneMs)
        meshTxn.hopAckDeadline = meshTxDoneMs + HOP_ACK_MS;
    if (!meshTxn.hopAcked && (int32_t)(now - meshTxn.hopAckDeadline) >= 0) {
        if (meshTxn.hopRetries < GW_HOP_RETRIES) {
            // Same bytes again (same msgId): a relay forwards it, the valve ignores a repeat.
            meshTxn.hopRetries++;
            Serial.printf("[MESH] No link-ACK from first hop V%u — resend %u/%d\n",
                          meshTxn.lastPath[0], meshTxn.hopRetries, GW_HOP_RETRIES);
            meshTxDoneMs = 0;
            meshTxn.deadlineAnchored = false;
            meshTxn.hopAckDeadline = now + HOP_ACK_MS + LBT_MAX_WAIT_MS + 1500;
            meshSendLast();
            return;
        }
        meshTxn.hopAcked = true;
        meshTxn.hopSilent = true;
        if (meshTxn.attempt < meshTxn.maxAtt && !meshTxn.job.motorMesh) {
            Serial.printf("[MESH] First hop V%u silent after %d sends — next route now\n",
                          meshTxn.lastPath[0], GW_HOP_RETRIES + 1);
            meshTxn.deadline = now;           // handled below as a failed attempt
            meshTxn.deadlineAnchored = true;
        } else {
            Serial.printf("[MESH] No link-ACK from first hop V%u — still waiting for the result\n",
                          meshTxn.lastPath[0]);
        }
    }

    if ((int32_t)(now - meshTxn.deadline) < 0) return;
    // This attempt failed (no result in time, or a relay reported no way on).
    if (meshTxn.hopSilent && !meshTxn.job.motorMesh) {      // first hop never answered
        uint8_t first = meshTxn.lastPath[0];
        if (first != meshTxn.job.vId) markSuspect(first, "first hop gave no link-ACK");
    }
    if (!meshTxn.job.motorMesh) {
        for (uint8_t i = 0; i + 1 < meshTxn.lastLen; i++) meshTxn.banMask |= srBit(meshTxn.lastPath[i]);
        if (meshTxn.lastLen == 1) meshTxn.directFailed = true;   // e.g. GW>1 failed -> try GW>5>1
    }
    if (meshTxn.attempt < meshTxn.maxAtt && !meshTxn.job.motorMesh &&
        uxQueueMessagesWaiting(meshJobQueue) > 0 && parkCurrent())
        return;                              // other commands first; this one resumes later
    if (meshTxn.attempt < meshTxn.maxAtt && !meshTxn.job.motorMesh) {
        meshTxn.attempt++;
        diag.cmdRetries++;
        Serial.printf("🔁 VId:%u — %s, attempt %u/%u on another route (same msgId:%lu)\n",
                      meshTxn.job.vId, meshTxn.routeFailed ? "relay reported no way on" : "no result in time",
                      meshTxn.attempt, meshTxn.maxAtt, (unsigned long)meshTxn.job.msgId);
        meshTxn.hopSilent = false;
        meshTransmit();
        return;
    }
    meshFail();                              // all attempts used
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
    // v10 compact keys (node v7 reads both): "t":"c" = command_broadcast, "u" = UId,
    // "m" = msgId. Saves 25 B so a re-routed command still fits in one LoRa packet.
    doc["t"]       = "c";
    doc["u"]       = DEVICE_ID;
    doc["VId"]     = j.vId;
    doc["m"]       = j.msgId;
    doc["valve"]   = valve;            // (v10: "hop" and "device" are no longer sent — the node
                                       //  does not use them, and the route needs the room)
    doc["command"] = cmd;
    if (fid.length()) doc["FId"] = fid;
    if (bid.length()) doc["BId"] = bid;

    // room for the longest route (+"path"/"pathIndex") and relay re-routes (+"x"/"rp")
    if (measureJson(doc) + 3 * SR_MAXLEN + 50 > LORA_MAX_BODY) {
        Serial.println("❌ Valve CMD too long for LoRa — dropped");
        return;
    }
    j.payloadLen = (uint16_t)serializeJson(doc, j.payload, sizeof(j.payload));

    strlcpy(j.deviceId, device.c_str(), sizeof(j.deviceId));
    strlcpy(j.fid, fid.c_str(), sizeof(j.fid));
    strlcpy(j.bid, bid.c_str(), sizeof(j.bid));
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
        Serial.printf("📡 MOTOR CMD (sent once) → node:0x%02X  dev:%s  state:%s\n",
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

    DynamicJsonDocument doc(1024);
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
        uint32_t mask = 0;                 // bit v = valve v (1..16)
        if (doc["VIds"].is<JsonArray>()) {
            for (JsonVariant v : doc["VIds"].as<JsonArray>()) {
                int id = v.as<int>();
                if (id >= 1 && id <= MAX_VALVES) mask |= (1UL << id);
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

    StaticJsonDocument<768> pkt;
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

// GitHub release links (and some other hosts) redirect to a DIFFERENT server
// (github.com -> release-assets.githubusercontent.com). HTTPClient's built-in
// redirect reuses the first TLS connection for the new host and fails with
// "-2 send header failed". So the redirect chain is followed here with HEAD
// requests, each on a fresh connection, and the download then starts directly
// on the final URL. Done before every attempt: GitHub's signed link expires.
static String resolveOtaUrl(const String& url) {
    String cur = url;
    for (int hop = 0; hop < 5; hop++) {
        WiFiClientSecure c;
        c.setInsecure();
        c.setTimeout(15000);
        HTTPClient http;
        if (!http.begin(c, cur)) { Serial.println("   URL check: bad URL"); break; }
        http.setReuse(false);
        http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
        const char* hdrs[] = { "Location" };
        http.collectHeaders(hdrs, 1);
        int code = http.sendRequest("HEAD");
        String loc = http.header("Location");
        http.end();
        bool redirect = (code == 301 || code == 302 || code == 303 || code == 307 || code == 308);
        if (!redirect || !loc.length()) {
            Serial.printf("   URL check: HTTP %d%s\n", code, code == 200 ? " (file found)" : "");
            break;
        }
        if (loc.startsWith("/")) {                       // relative redirect: keep scheme+host
            int p = cur.indexOf('/', 8);
            loc = (p > 0 ? cur.substring(0, p) : cur) + loc;
        }
        Serial.printf("   redirect %d -> %.70s...\n", code, loc.c_str());
        cur = loc;
    }
    return cur;
}

// Own HTTPS download -> flash, used instead of the library's httpUpdate.
// httpUpdate decides "is this firmware?" with ONE peek() on the TLS stream right
// after the headers; if that first TLS record has not fully arrived it fails with
// "-106 Verify Bin Header Failed" even for a valid file. Here the body is read
// with a proper timeout, the first byte (0xE9) is checked on real data, and the
// progress is printed.
static uint8_t otaBuf[4096];
static bool otaDownloadAndFlash(const String& url, String& err) {
    WiFiClientSecure c;
    c.setInsecure();
    HTTPClient http;
    if (!http.begin(c, url)) { err = "bad URL"; return false; }
    http.setReuse(false);
    http.useHTTP10(true);                               // plain body, no chunked encoding
    http.setTimeout(15000);
    http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);   // already resolved
    int code = http.GET();
    if (code != 200) {
        err = (code < 0) ? http.errorToString(code) : String("HTTP ") + code;
        http.end();
        return false;
    }
    int len = http.getSize();
    if (len <= 0) { err = "server sent no file size"; http.end(); return false; }
    Serial.printf("   HTTP 200, file %d bytes\n", len);

    WiFiClient* s     = http.getStreamPtr();
    size_t   total    = 0;
    bool     started  = false;
    uint32_t lastData = millis();
    int      lastPct  = -10;

    while (total < (size_t)len) {
        int avail = s->available();
        if (avail <= 0) {
            if (!s->connected()) { err = "connection closed by server"; break; }
            if (millis() - lastData > 20000) { err = "download stalled (20 s no data)"; break; }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        size_t want = min((size_t)avail, sizeof(otaBuf));
        want = min(want, (size_t)len - total);
        int n = s->read(otaBuf, want);
        if (n <= 0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        lastData = millis();

        if (!started) {
            Serial.printf("   first bytes: %02X %02X %02X %02X\n",
                          otaBuf[0], n > 1 ? otaBuf[1] : 0, n > 2 ? otaBuf[2] : 0, n > 3 ? otaBuf[3] : 0);
            if (otaBuf[0] != 0xE9) { err = "not an ESP32 firmware file (first byte is not E9)"; break; }
            if (!Update.begin(len, U_FLASH)) { err = String("cannot start: ") + Update.errorString(); break; }
            started = true;
        }
        if (Update.write(otaBuf, n) != (size_t)n) {
            err = String("flash write failed: ") + Update.errorString();
            break;
        }
        total += n;
        int pct = (int)((uint64_t)total * 100 / len);
        if (pct >= lastPct + 10) { lastPct = pct; Serial.printf("   %d %% (%u / %d bytes)\n", pct, (unsigned)total, len); }
    }
    http.end();

    if (total != (size_t)len) {
        if (started) Update.abort();
        if (!err.length()) err = String("download incomplete ") + total + "/" + len;
        return false;
    }
    if (!Update.end(true)) { err = String("image rejected: ") + Update.errorString(); return false; }
    return true;
}

// Gateway self-OTA (GSM build): joins wifi_ssid / wifi_pass from the OTA payload,
// downloads over that WiFi and reboots. MQTT keeps running over LTE meanwhile, so
// valve commands are still served and a failure is reported at once.
void selfOtaUpdate(const char* deviceType, const char* uid,
                   const char* ssid, const char* pass, const char* url) {
    if (!ssid || !strlen(ssid)) {
        publishOtaAck(false, uid, deviceType, "missing wifi_ssid");
        return;
    }
    Serial.printf("📶 Gateway OTA: joining WiFi '%s'...\n", ssid);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(ssid, pass ? pass : "");
    uint32_t wifiDeadline = millis() + SELF_OTA_WIFI_MS;
    while (WiFi.status() != WL_CONNECTED && (int32_t)(wifiDeadline - millis()) > 0)
        vTaskDelay(pdMS_TO_TICKS(250));
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("❌ Gateway OTA: WiFi join failed");
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        publishOtaAck(false, uid, deviceType, "wifi join failed");
        return;
    }
    Serial.printf("✅ WiFi joined | IP: %s  RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());

    selfOtaBusy = true;

    Serial.printf("📶 Gateway OTA: downloading %s\n", url);
    Serial.printf("Free heap before OTA: %u bytes (largest block %u)\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap());

    const int MAX_ATTEMPTS = 3;
    String err;
    for (int attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
        Serial.printf("Gateway OTA attempt %d/%d...\n", attempt, MAX_ATTEMPTS);
        err = "";
        String finalUrl = resolveOtaUrl(String(url));   // GitHub redirect -> fresh connection
        if (otaDownloadAndFlash(finalUrl, err)) {
            Serial.println("✅ Gateway OTA: firmware written and verified — rebooting in 1 s");
            vTaskDelay(pdMS_TO_TICKS(1000));
            ESP.restart();
        }
        Serial.printf("  attempt %d failed: %s (free heap %u, largest block %u)\n", attempt, err.c_str(),
                      ESP.getFreeHeap(), ESP.getMaxAllocHeap());
        if (err.startsWith("not an ESP32")) break;       // wrong file: retrying will not help
        if (attempt < MAX_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(3000));
    }

    selfOtaBusy = false;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    publishOtaAck(false, uid, deviceType, err.c_str());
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
    strlcpy(job.uid,  doc["UId"] | DEVICE_ID, sizeof(job.uid));
    strlcpy(job.ssid, doc["wifi_ssid"] | "",  sizeof(job.ssid));
    strlcpy(job.pass, doc["wifi_pass"] | "",  sizeof(job.pass));
    strlcpy(job.url,  url,                    sizeof(job.url));
    if (!strlen(job.ssid)) {
        publishOtaAck(false, job.uid, deviceType, "missing wifi_ssid");
        return;
    }

    if (xQueueSend(otaJobQueue, &job, 0) != pdTRUE)
        publishOtaAck(false, job.uid, deviceType, "OTA already in progress");
    else
        Serial.println("📨 Self-OTA job queued — handing off to otaTask");
}

// =============================================================================
//  SECTION 20 — LTE / MQTT CONNECT  (A7670)
// =============================================================================

// Power-up, LTE-only, network, data, clock. Returns false if no network in time.
static bool mqttServiceStart();

// AWS messages (from modem.mqtt_handle on mqttTask) and bench-console commands
// (consoleTask) both go through mqttCallback; this lock runs them one at a time.
static SemaphoreHandle_t cbMutex = nullptr;
static void mqttCallbackLocked(const char* topic, const uint8_t* payload, uint32_t len) {
    if (cbMutex) xSemaphoreTake(cbMutex, portMAX_DELAY);
    mqttCallback(topic, payload, len);
    if (cbMutex) xSemaphoreGive(cbMutex);
}

static bool mqttStarted = false;      // mqtt_begin done since the last LTE bring-up
static bool lteBringUp(bool powerKey) {
    mqttStarted = false;                            // new data session: start MQTT again
    if (powerKey) {
        pinMode(MODEM_PWKEY, OUTPUT);
        digitalWrite(MODEM_PWKEY, LOW);
        vTaskDelay(pdMS_TO_TICKS(1500));
        digitalWrite(MODEM_PWKEY, HIGH);
        vTaskDelay(pdMS_TO_TICKS(5000));
        Serial.println("📶 Modem booting...");
        if (!modem.init()) Serial.println("⚠️ modem.init() failed — retrying with restart");
        vTaskDelay(pdMS_TO_TICKS(500));
        Serial.println("📶 Modem: " + modem.getModemInfo());
    }
    modem.sendAT("+CNMP=38");                       // LTE only
    modem.waitResponse();

    Serial.println("📶 Waiting for network...");
    uint32_t deadline = millis() + NET_WAIT_MS;
    while (!modem.waitForNetwork(5000)) {
        dState.gsmCSQ = modem.getSignalQuality();
        Serial.printf("⏳ Registering... CSQ %d\n", dState.gsmCSQ);
        if ((int32_t)(millis() - deadline) > 0) return false;
    }
    Serial.println("✅ Network registered");

    for (int i = 0; i < 6 && !modem.gprsConnect(apn, gprsUser, gprsPass); i++) {
        Serial.println("⏳ Data connect retry in 5 s...");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    if (!modem.isGprsConnected()) return false;
    Serial.println("✅ LTE data connected | IP: " + modem.localIP().toString());

    modem.NTPServerSync("pool.ntp.org", 20);        // TLS needs a correct clock
    vTaskDelay(pdMS_TO_TICKS(2000));
    Serial.println("✅ NTP done");
    return true;                                    // MQTT service is started in CONNECTING
}

// Starts the modem's MQTT service and gives it the AWS certificates.
// ORDER MATTERS (LilyGO TinyGSM A76xx): mqtt_begin() clears the certificate
// pointers, so the certificates are set AFTER it; mqtt_connect() then writes them
// into the modem (CCERTDOWN) on every connect.
// mqtt_begin() returns false on some A7670 firmware (e.g. A7670M6_V1.11.1) when the
// modem's MQTT service is still running from before an ESP32 reset (the modem kept
// power). The service is usable anyway, so this is only logged — as gateway v5.3/v6.x
// did — and mqtt_connect() decides. A real failure shows up there.
static bool mqttServiceStart() {
    if (!modem.mqtt_begin(true))                 // also closes any old/half-open session
        Serial.println("⚠️ mqtt_begin returned false (MQTT service probably already running) — connecting anyway");
    vTaskDelay(pdMS_TO_TICKS(300));
    modem.mqtt_set_certificate(root_ca, certificate, privateKey);
    modem.mqtt_set_callback(mqttCallbackLocked);
    return true;
}

bool mqttConnectOnce(bool hadSession) {
    // A7670 can refuse every new CMQTTCONNECT after an unclean drop until the old
    // session is released, so the MQTT service is restarted first (mqtt_begin
    // disconnects + releases every client) and the certificates are set again.
    if (!mqttStarted || hadSession) { mqttServiceStart(); mqttStarted = true; }
    if (!modem.mqtt_connect(0, broker, broker_port, client_id, NULL, NULL, MQTT_KEEPALIVE_S)) {
        Serial.println("❌ MQTT connect failed");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(500));                 // modem settles after the TLS handshake
    modem.mqtt_set_callback(mqttCallbackLocked);
    bool ok = modem.mqtt_subscribe(0, subscribe_topic, MQTT_SUB_QOS);
    ok      = modem.mqtt_subscribe(0, ota_subscribe_topic, MQTT_SUB_QOS) && ok;
    if (!ok) {
        Serial.println("❌ MQTT subscribe failed — check the AWS IoT policy");
        return false;                  // next attempt restarts the MQTT service
    }
    return true;
}

// =============================================================================
//  SECTION 21 — MQTT TASK  (Core 1, pri 3) — LTE
// =============================================================================

// -----------------------------------------------------------------------------
//  BENCH TEST CONSOLE (Serial Monitor, 115200, Newline) — works without AWS/Wi-Fi
//    cmd 4 A open        valve command to VId 4 (same path as an AWS command)
//    cmd 4 B close
//    motor on|off        motor command
//    json {...}          inject a full AWS "device/cmd" JSON
//    routes              print the static route table + node status
//  Commands typed here go through mqttCallback() exactly like AWS ones. The result
//  is printed on Serial (and published to AWS if MQTT is connected).
// -----------------------------------------------------------------------------
static void consoleInject(const char* json) {
    mqttCallbackLocked(subscribe_topic, (const uint8_t*)json, strlen(json));
}
static void serviceSerialConsole() {
    static char buf[480];
    static size_t n = 0;
    while (HwSerial.available()) {               // typed input: real UART (prints still go to Serial/web)
        char c = (char)HwSerial.read();
        if (c != '\n' && c != '\r') { if (n < sizeof(buf) - 1) buf[n++] = c; continue; }
        if (!n) continue;
        buf[n] = 0; n = 0;
        char* line = buf;
        while (*line == ' ') line++;
        int vid = 0; char valve[4] = "", cmd[8] = "";
        if (sscanf(line, "cmd %d %3s %7s", &vid, valve, cmd) == 3) {
            StaticJsonDocument<256> d;
            d["type"] = "command_broadcast"; d["UId"] = DEVICE_ID; d["device"] = "bench test";
            d["VId"] = vid; d["valve"] = valve; d["command"] = cmd;
            d["seq"] = millis();          // makes every typed command unique (duplicate filter)
            char js[256]; serializeJson(d, js, sizeof(js));
            Serial.printf("[CONSOLE] %s\n", js);
            consoleInject(js);
        } else if (sscanf(line, "motor %7s", cmd) == 1) {
            StaticJsonDocument<192> d;
            d["type"] = "command_broadcast"; d["UId"] = DEVICE_ID; d["device"] = "motor node";
            d["state"] = cmd; d["seq"] = millis();
            char js[192]; serializeJson(d, js, sizeof(js));
            Serial.printf("[CONSOLE] %s\n", js);
            consoleInject(js);
        } else if (!strncmp(line, "json ", 5)) {
            consoleInject(line + 5);
        } else if (!strcmp(line, "routes")) {
            printTopology();
        } else {
            Serial.println("[CONSOLE] commands: cmd <VId> <A|B> <open|close> | motor <on|off> | json {...} | routes");
        }
    }
}

void mqttTask(void* param) {
    bool lteUp = lteBringUp(true);
    dState.lteOnline = lteUp;

    enum State { WAIT_LTE, CONNECTING, CONNECTED };
    State    state         = lteUp ? CONNECTING : WAIT_LTE;
    bool     hadSession    = false;
    uint32_t retryDelay    = MQTT_RETRY_MIN_MS;
    uint32_t nextRetry     = 0;
    uint32_t lastSuccessMs = millis();
    uint32_t lastHandleMs  = 0;
    uint32_t lastCsqMs     = 0;
    bool     notified      = false;
    uint8_t  failCount     = 0;

    auto goOffline = [&](const char* why) {
        if (state == CONNECTED) {
            Serial.printf("⚠️ MQTT offline — %s\n", why);
            enqueueMqttStatus(false);
        }
        mqttOnline        = false;
        dState.mqttOnline = false;
        notified          = false;
    };

    for (;;) {
        uint32_t now = millis();

        if (now - lastHandleMs >= 10) {    // incoming AWS messages arrive here
            lastHandleMs = now;
            if (state == CONNECTED) modem.mqtt_handle(20);   // waits max 20 ms for a message
        }

        if (now - lastCsqMs >= 10000UL) {
            lastCsqMs     = now;
            dState.gsmCSQ = modem.getSignalQuality();
        }

        if (state != CONNECTED && (now - lastSuccessMs) > NO_MQTT_RESTART_MS) {
            Serial.println("🔄 No MQTT for 20 min — restarting gateway");
            vTaskDelay(pdMS_TO_TICKS(200));
            ESP.restart();
        }

        // LTE watchdog: no MQTT for 10 min -> restart the modem and bring it up again.
        static uint32_t lastModemRestart = 0;
        if (state != CONNECTED && (now - lastSuccessMs) > LTE_WATCHDOG_MS &&
            (now - lastModemRestart) > LTE_WATCHDOG_MS) {
            lastModemRestart = now;
            diag.lteWatchdogFires++;
            Serial.println("🔄 LTE watchdog — restarting modem");
            modem.restart();
            vTaskDelay(pdMS_TO_TICKS(5000));
            lteUp = lteBringUp(false);
            dState.lteOnline = lteUp;
            hadSession = false;
            state      = lteUp ? CONNECTING : WAIT_LTE;
            retryDelay = MQTT_RETRY_MIN_MS;
            nextRetry  = 0;
            continue;
        }

        switch (state) {
        case WAIT_LTE:
            if (now < nextRetry) break;
            lteUp = lteBringUp(false);
            dState.lteOnline = lteUp;
            if (lteUp) { state = CONNECTING; nextRetry = 0; }
            else         nextRetry = millis() + 30000UL;
            break;

        case CONNECTING:
            if (now < nextRetry) break;
            if (!modem.isNetworkConnected() || !modem.isGprsConnected()) {
                Serial.println("📶 LTE lost — reconnecting");
                dState.lteOnline = false;
                state = WAIT_LTE; nextRetry = 0;
                break;
            }
            Serial.println("🔌 MQTT connecting...");
            if (mqttConnectOnce(hadSession)) {
                state             = CONNECTED;
                hadSession        = true;
                retryDelay        = MQTT_RETRY_MIN_MS;
                lastSuccessMs     = millis();
                failCount         = 0;
                mqttOnline        = true;
                dState.mqttOnline = true;
                dState.lteOnline  = true;
                diag.mqttReconnects++;
                Serial.println("✅ MQTT connected (LTE)");
            } else {
                hadSession = true;         // a half-open attempt is closed before the next one
                Serial.printf("❌ MQTT connect failed — retry in %lu s\n", retryDelay / 1000);
                nextRetry  = millis() + retryDelay;
                retryDelay = min(retryDelay * 2, (uint32_t)MQTT_RETRY_MAX_MS);
            }
            break;

        case CONNECTED:
            if (!modem.mqtt_connected()) {
                goOffline("connection dropped");
                state     = CONNECTING;
                nextRetry = millis() + retryDelay;
                break;
            }
            if (!notified) {
                enqueueMqttStatus(true);
                notified = true;
            }
            lastSuccessMs = now;

            {
                MqttPubReq req;
                if (xQueueReceive(mqttPubQueue, &req, 0) == pdTRUE) {
                    if (modem.mqtt_publish(0, req.topic, req.payload, 0)) {
                        diag.mqttPubOk++;
                        failCount = 0;
                        Serial.printf("✅ Published → [%s]: %s\n", req.topic, req.payload);
                    } else {
                        diag.mqttPubFail++;
                        Serial.println("❌ Publish failed — re-queuing");
                        xQueueSendToFront(mqttPubQueue, &req, 0);
                        if (++failCount >= MAX_MQTT_FAILURES) {
                            failCount = 0;
                            goOffline("repeated publish failures");
                            state     = CONNECTING;
                            nextRetry = millis() + retryDelay;
                        }
                    }
                }
            }
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Bench console in its own task: it answers even while mqttTask is busy bringing
// up LTE (no SIM on the bench = network wait of 90 s at a time).
void consoleTask(void* param) {
    for (;;) {
        serviceSerialConsole();
        vTaskDelay(pdMS_TO_TICKS(20));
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

    Serial.printf("❌ NO ACK — %s (%s) after %d attempts (not published)\n",
                  p.deviceId, p.actuator, CMD_MAX_RETRIES + 1);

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
    Serial.printf("✅ Motor ACK received from %s (%s)\n", p.deviceId, p.actuator);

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

// ---- Valve node v5.0 compact packets -----------------------------------------
// Result code "s" -> the status text the v4.x node used to send (same text as the
// node's own web console), so relay_ack "status" on AWS looks exactly as before.
static void ackStatusText(int code, const char* valve, int rr, char* out, size_t sz) {
    switch (code) {
        case 1:  snprintf(out, sz, "Valve %s OPEN_PULSE_COMPLETED", valve);  break;
        case 2:  snprintf(out, sz, "Valve %s CLOSE_PULSE_COMPLETED", valve); break;
        case 3:  snprintf(out, sz, "Valve %s already open", valve);          break;
        case 4:  snprintf(out, sz, "Valve %s already closed", valve);        break;
        case 5:  strlcpy(out, "duplicate — previously processed; no new pulse", sz); break;
        case 6:  strlcpy(out, "rejected — invalid valve or command", sz);   break;
        case 7:  strlcpy(out, "rejected — FId mismatch", sz);               break;
        case 8:  strlcpy(out, "rejected — BId mismatch", sz);               break;
        case 26: strlcpy(out, "busy — another pulse running", sz);         break;
        case 27: strlcpy(out, "busy — this command is running", sz);       break;
        case 9:  if (rr >= 0) snprintf(out, sz, "UNCERTAIN_AFTER_RESET rr=%d", rr);
                 else         strlcpy(out, "UNCERTAIN_AFTER_RESET", sz);
                 break;
        default: snprintf(out, sz, "unknown result (s=%d)", code);         break;
    }
}

static const char* otaDetailText(int code) {
    switch (code) {
        case 20: return "firmware written; rebooting";
        case 21: return "WiFi connection failed";
        case 22: return "missing WiFi SSID or firmware URL";
        case 23: return "farm/block identity mismatch";
        case 25: return "no update available";
        default: return "HTTP update failed";                       // 24 and unknown
    }
}

// Adds the long key names to a compact packet ("t":"a" -> "type":"ack", "t":"n" -> "nbr",
// u->UId, v->VId, m->msgId, r->replyTo, k->ackTo, b->bat). Long-format packets
// (route adverts, motor, old valve nodes) are left untouched.
static void normalizeCompactPacket(JsonDocument& d) {
    if (d.containsKey("type") || !d["t"].is<const char*>()) return;
    const char* t = d["t"];
    const char* longType = !strcmp(t, "a") ? "ack" : !strcmp(t, "o") ? "ota_ack"
                         : !strcmp(t, "k") ? "link_ack" : !strcmp(t, "n") ? "nbr"
                         : !strcmp(t, "h") ? "hello" : !strcmp(t, "f") ? "route_fail" : nullptr;
    if (!longType) return;
    d["type"] = longType;
    static const char* const KEYS[][2] = {
        {"u","UId"}, {"v","VId"}, {"m","msgId"}, {"r","replyTo"}, {"k","ackTo"}, {"b","bat"} };
    for (auto& k : KEYS)
        if (d.containsKey(k[0]) && !d.containsKey(k[1])) d[k[1]] = d[k[0]];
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
        bool inFlight = x.active && j.kind == MK_CMD && x.job.vId == vId && x.job.msgId == replyTo;
        if (!inFlight && (loraDoc["s"] | -1) == 27) {     // "still pulsing" for a parked/late job:
            Serial.printf("⏳ VId:%d still executing msgId:%lu — its result will follow\n",   // keep its slot
                          vId, (unsigned long)replyTo);
            return;
        }
        MeshJob lateJob; uint8_t lateFirst = 0;
        bool late = !inFlight && takeLateJob((uint8_t)vId, replyTo, lateJob, lateFirst);
        if (late) dropParked((uint8_t)vId, replyTo);
        if (!inFlight && !late) {
            Serial.printf("⏭ Stale/duplicate ACK VId:%d (no matching command in flight)\n", vId);
            return;
        }
        const MeshJob& jj = inFlight ? x.job : lateJob;

        diag.cmdAckAttempt1++;
        clearError();

        char result[22];
        snprintf(result, sizeof(result), late ? "V%d ACK (late)" : "V%d ACK", vId);
        setRetryResult(result);

        // Result: v5.0 nodes send a numeric code "s"; v4.x nodes send "status" text.
        char statusBuf[64];
        const char* rawStatus;
        int code = -1;
        if (loraDoc.containsKey("s")) {
            code = loraDoc["s"] | 0;
            ackStatusText(code, jj.valve, loraDoc["rr"] | -1, statusBuf, sizeof(statusBuf));
            rawStatus = statusBuf;
        } else {
            rawStatus = loraDoc["status"] | "";
        }
        bool rejected = (code >= 6 && code <= 8) || strcasestr(rawStatus, "rejected");

        // A retry reached the valve while the pulse of the FIRST attempt was still running:
        // not a result. Keep waiting — the valve sends the real result when the pulse ends.
        if (code == 27) {
            Serial.printf("⏳ VId:%d is executing msgId:%lu (retry arrived during the pulse) — waiting for its result\n",
                          vId, (unsigned long)replyTo);
            if (inFlight && (int32_t)(x.deadline - (millis() + 20000UL)) < 0) {
                x.deadline = millis() + 20000UL; x.deadlineAnchored = true;
            }
            return;
        }

        // Same relay_ack as gateway v8.1 sent to AWS.
        StaticJsonDocument<768> mqttDoc;
        mqttDoc["type"]   = "relay_ack";
        mqttDoc["UId"]    = DEVICE_ID;
        mqttDoc["VId"]    = vId;
        char devBuf[12];
        snprintf(devBuf, sizeof(devBuf), "DId%d", vId);             // relay_ack "device": e.g. "DId4"
        mqttDoc["device"] = (const char*)devBuf;

        mqttDoc["status"]   = rawStatus;
        char actuator[12];
        snprintf(actuator, sizeof(actuator), "Valve %s", jj.valve);
        mqttDoc["actuator"] = (const char*)actuator;
        mqttDoc["state"]    = rejected ? "rejected" : jj.cmd;

        if (loraDoc.containsKey("FId")) mqttDoc["FId"] = loraDoc["FId"];
        else if (jj.fid[0])              mqttDoc["FId"] = (const char*)jj.fid;
        if (loraDoc.containsKey("BId")) mqttDoc["BId"] = loraDoc["BId"];
        else if (jj.bid[0])              mqttDoc["BId"] = (const char*)jj.bid;

        if (loraDoc.containsKey("bat")) mqttDoc["bat"] = loraDoc["bat"];
        if (loraDoc.containsKey("bv"))  mqttDoc["bv"]  = loraDoc["bv"];   // v4.x nodes only
        if (loraDoc.containsKey("ib"))  mqttDoc["ib"]  = loraDoc["ib"];
        if (loraDoc.containsKey("cs"))  mqttDoc["cs"]  = loraDoc["cs"];

        Serial.printf("✅ ACK matched%s — VId:%d msgId:%lu s=%d (%s)\n", late ? " (LATE, job had ended)" : "",
                      vId, (unsigned long)replyTo, code, rawStatus);
        if ((loraDoc["bat"] | -1) < 0)
            Serial.printf("⚠️ VId:%d reports bat:-1 — its INA219 is not responding\n", vId);
        queueMqttDoc(publish_topic, mqttDoc, "relay_ack");

        // The route worked: every node on it is alive. Nodes a relay had to go around ("x")
        // are avoided for a while. Remember the route that really worked.
        (void)lateFirst;
        markAlive((uint8_t)vId);
        uint8_t used[SR_MAXLEN]; uint8_t ul = 0;
        JsonArray ap = loraDoc["p"].as<JsonArray>();
        for (int i = (int)ap.size() - 2; i >= 0 && ul < SR_MAXLEN; i--) used[ul++] = ap[i] | 0;   // reverse, without GW
        for (uint8_t i = 0; i < ul; i++) markAlive(used[i]);
        if (ul < SR_MAXLEN) used[ul++] = (uint8_t)vId;
        for (JsonVariant e : loraDoc["x"].as<JsonArray>()) markSuspect(e | 0, "a relay had to go around it");
        NodeState& ns = nodes[vId];
        ns.lastLen = ul; memcpy(ns.lastPath, used, ul);
        ns.lastViaBackup = !sameAsParentRoute((uint8_t)vId, used, ul);
        char rt[64]; pathToText(used, ul, rt, sizeof(rt));
        Serial.printf("   route used: %s%s%s\n", rt, ns.lastViaBackup ? "  (BACKUP route)" : "  (parent route)",
                      loraDoc["x"].size() ? "  — relay re-routed around a dead node" : "");
        if (inFlight) meshFinish();
        return;
    }

    if (strcmp(type, "ota_ack") == 0) {
        const char* status;
        const char* detail;
        bool ok;
        if (loraDoc.containsKey("s")) {                 // v5.0: code 20 = written, rebooting
            int c  = loraDoc["s"] | 0;
            ok     = (c == 20);
            status = ok ? "ok" : "fail";
            detail = otaDetailText(c);
        } else {                                        // v4.x: status + detail text
            status = loraDoc["status"] | "ok";
            ok     = (strcasecmp(status, "fail") != 0);
            detail = loraDoc["detail"] | "";
        }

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
    d["t"]="k"; d["u"]=DEVICE_ID; d["k"]=packetId;   // compact v5.0 link_ack
    LoRaTxPacket tx;
    tx.dest=dest; tx.src=NODE3_ID; tx.noLbt=true;
    tx.len=(uint16_t)serializeJson(d,(char*)tx.buf,sizeof(tx.buf));
    // FRONT of the queue: a link-ACK must never wait behind a command that is itself
    // waiting for a clear channel. Otherwise the ACK goes out just as the node answers
    // the command, and the two collide (seen on hardware: command delivered, link-ACK lost).
    if (tx.len && xQueueSendToFront(meshTxQueue,&tx,0)!=pdTRUE)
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

    DynamicJsonDocument doc(1536);
    if (deserializeJson(doc, payload) != DeserializationError::Ok) {
        diag.rxDroppedJson++;
        setError(ERR_JSON_PARSE);
        Serial.printf("❌ JSON parse fail src:0x%02X\n", pkt.src);
        return;
    }
    normalizeCompactPacket(doc);          // valve node v5.0 compact ack / ota_ack / link_ack

    const char* type = doc["type"] | "";

    if (strcmp(type,"hello")==0) {                     // valve node v7: alive + firmware + battery
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        handleHello(doc, pkt.src, pkt.rssi);
        return;
    }
    if (strcmp(type,"route_fail")==0) {                // a relay cannot reach the target
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        handleRouteFail(doc, pkt.src);
        return;
    }
    if (strcmp(type,"nbr")==0 || strcmp(type,"route_adv")==0) {   // old dynamic-mesh node
        if (pkt.dest==NODE3_ID && doc["msgId"].is<uint32_t>())
            sendGatewayLinkAck(pkt.src,doc["msgId"].as<uint32_t>());
        Serial.printf("⚠️ %s from 0x%02X: node runs old firmware (v6 or older) — flash it with v7.0\n",
                      type, pkt.src);
        return;
    }
    if (strcmp(type,"link_ack")==0) {
        uint32_t ackTo=doc["ackTo"]|0u;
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
                    Serial.printf("\n❌ No motor ACK within %lu s for %s (%s)\n", CMD_RETRY_MS / 1000,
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
    if (csq == 99 || csq <= 0) return 0;   // 99 = not known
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
        int n = snprintf(line, size, "%s TRY %u/%u %lds", who, meshTxn.attempt, meshTxn.maxAtt, secs);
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
    oledDrawSignalBars(96, 0, csqToGsmBars(dState.gsmCSQ));

    display.setCursor(0, 16);
    display.print("LORA:");
    display.print(dState.loraActive ? "OK" : "FAIL");
    display.setCursor(64, 16);
    display.print("MQTT:");
    display.print(dState.mqttOnline ? "OK" : (dState.lteOnline ? "--" : "NOLTE"));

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
    Serial.println("\n══════════ GATEWAY v10.1 (WiFi, STATIC routes, SF9) DIAGNOSTICS ══════════");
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
    Serial.printf("  GSM CSQ:           %d (%s)\n", dState.gsmCSQ,
                  dState.lteOnline ? "LTE up" : "LTE down");
    Serial.printf("  Free heap:         %u B (largest block %u, lowest ever %u)\n", esp_get_free_heap_size(),
                  ESP.getMaxAllocHeap(), ESP.getMinFreeHeap());
    Serial.printf("  Stack HWM lora/mqtt/app/disp: %u / %u / %u / %u\n",
                  uxTaskGetStackHighWaterMark(loraTaskHandle),
                  uxTaskGetStackHighWaterMark(mqttTaskHandle),
                  uxTaskGetStackHighWaterMark(appTaskHandle),
                  uxTaskGetStackHighWaterMark(displayTaskHandle));
    if (meshTxn.active)
        Serial.printf("  ⏳ In flight: %s %s%u msgId:%lu attempt %u/%d\n",
                      meshTxn.job.kind == MK_OTA ? "OTA" : "CMD",
                      meshTxn.job.motorMesh ? "MOTOR " : "VId:", meshTxn.job.vId,
                      (unsigned long)meshTxn.job.msgId, meshTxn.attempt, meshTxn.maxAtt);
    if (pendingCmd[PENDING_MOTOR_IDX].active)
        Serial.printf("  ⏳ Motor command waiting for ACK\n");
    printTopology();
    Serial.println("═══════════════════════════════════════════════════════════\n");
}

// =============================================================================
//  SECTION 30 — SETUP
// =============================================================================

void setup() {
    Serial.begin(115200);
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
    WiFi.mode(WIFI_OFF);               // WiFi only for gateway self-OTA
    delay(1000);

    Wire.begin(OLED_SDA, OLED_SCL);
    if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        oledOK = true;
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(20, 20);
        display.println("AgriInverse GW");
        display.setCursor(8, 35);
        display.println("v10 LTE SF9 static");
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
    cbMutex      = xSemaphoreCreateMutex();
    memset(jobKeys, 0, sizeof(jobKeys));

    if (!rxQueue || !txHiQueue || !txLoQueue || !meshTxQueue || !meshJobQueue ||
        !mqttPubQueue || !otaJobQueue || !jobKeyMutex || !cbMutex) {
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
    Serial.printf("✅ LoRa ready — SF%d/BW125/CR%d/0x%02X\n", LORA_SF, LORA_CR, LORA_SYNCWORD);

    // v10.1: longer task watchdog. Still reboots a gateway that is really stuck.
#if ESP_IDF_VERSION_MAJOR >= 5
    {
        esp_task_wdt_config_t wc = {};
        wc.timeout_ms     = GW_WDT_TIMEOUT_S * 1000UL;
        wc.idle_core_mask = (1 << 0) | (1 << 1);   // idle tasks of both cores
        wc.trigger_panic  = true;
        if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
    }
#else
    esp_task_wdt_init(GW_WDT_TIMEOUT_S, true);
#endif
    Serial.printf("✅ Task watchdog: %d s\n", GW_WDT_TIMEOUT_S);

    srErrors = srValidate(srErrText, sizeof(srErrText));
    if (srErrors) Serial.printf("❌ StaticRoutes.h has %d error(s): %s\n", srErrors, srErrText);
    else          Serial.printf("✅ StaticRoutes.h: %u valve nodes, table OK\n", (unsigned)SR_COUNT);
    printTopology();

    xTaskCreatePinnedToCore(loraTask,    "LoRa",    6144,  NULL, 3, &loraTaskHandle,    0);
    xTaskCreatePinnedToCore(mqttTask,    "MQTT",    9216,  NULL, 3, &mqttTaskHandle,    1);
    xTaskCreatePinnedToCore(appTask,     "App",     8192,  NULL, 2, &appTaskHandle,     1);
    xTaskCreatePinnedToCore(displayTask, "Display", 3072,  NULL, 1, &displayTaskHandle, 1);
    xTaskCreatePinnedToCore(otaTask,     "OTA",     8192,  NULL, 1, &otaTaskHandle,     1);
    xTaskCreatePinnedToCore(consoleTask, "Console", 8192,  NULL, 1, NULL,               1);

    Serial.println("✅ AgriInverse gateway v10.1 (LTE/GSM, SF9, STATIC routes) started");
    vTaskSuspend(NULL);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
