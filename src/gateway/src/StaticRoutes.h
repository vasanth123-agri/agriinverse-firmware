// =============================================================================
//  StaticRoutes.h — THE STATIC ROUTE TABLE (v7 / gateway v10)
//
//  ONE table for the whole field. The SAME file must be in the gateway folder and
//  in the valve-node folder. After editing it, flash the gateway AND every node.
//
//  Every valve node has:
//     parent   the node it normally talks to, one step closer to the gateway
//     backup1  first alternative (used if the parent does not answer)
//     backup2  second alternative (used if parent AND backup1 do not answer)
//  SR_GW = the gateway (0xBB) at the GSM / fertigation room.
//
//  HOW IT IS USED
//   * Command: gateway -> parent chain -> valve. Example V14:
//        GW -> V7 -> V9 -> V11 -> V13 -> V14
//   * Ack: exactly the same nodes in reverse: V14 -> V13 -> V11 -> V9 -> V7 -> GW
//   * If site RSSI shows GW–V8 stronger than GW–V7, swap V9's parent/backup1 (7 <-> 8).
//   * A relay whose next hop does not link-ACK (3 tries) re-routes the packet itself
//     through backups from this table, avoiding nodes that failed. The packet carries
//     the route it really took, so the ack still comes back on that same route.
//   * Links are two-way: "V9 backup1 = V7" means V7 can also reach V9 over that link.
//
//  RULES (checked at boot on the gateway and on every node — errors are printed):
//   * every VId 1..SR_MAX_ID appears at most once
//   * parent chains end at the gateway, no loops
//   * parent / backups are different from each other and from the node itself
//   * a backup must not be further from the gateway than the node itself
//     (otherwise a failure could send traffic away from the gateway)
//
//  v10.1: positions from the farm KML (V1 is 236 m out, in the north-west, via V16;
//  V7 is 1 hop and starts the south trunk). Map distances only — before relying
//  !!! on it, check every parent/backup link on site: open the node's web page
//  !!! (AgriNode-<id> Wi-Fi, http://192.168.4.1) -> "Static links" shows the RSSI the
//  !!! node hears from its parent and backups. Keep links better than about -110 dBm.
// =============================================================================
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define SR_GW      0xBB     // gateway address
#define SR_MAX_ID  16       // highest valve-node address (= node MAX_VALVE_ID / gateway MAX_VALVES)
#define SR_MAXLEN  15       // longest route, hops after the gateway

struct SrEntry { uint8_t vid, parent, backup1, backup2; };

// ----------------------------------------------------------------------------------
//  EDIT HERE — one line per valve node.   ~distance of each link in metres (from map)
// ----------------------------------------------------------------------------------
static const SrEntry SR_TABLE[] = {
//   VId   parent   backup1  backup2      hop  link lengths from the KML (parent / backup1 / backup2)
    {  6,  SR_GW,     5,       7 },     //  1   GW 41 m  / V5 62 m  / V7 72 m
    {  5,  SR_GW,     6,       7 },     //  1   GW 85 m  / V6 62 m  / V7 17 m
    {  7,  SR_GW,     5,       6 },     //  1   GW 100 m / V5 17 m  / V6 72 m   <- start of the south trunk
    {  4,  SR_GW,     7,       5 },     //  1   GW 123 m / V7 38 m  / V5 43 m
    {  8,  SR_GW,     7,       5 },     //  1   GW 128 m / V7 39 m  / V5 55 m
    {  2,      4,     7,       5 },     //  2   V4 41 m  / V7 79 m  / V5 83 m
    { 16,      4,     2,       7 },     //  2   V4 76 m  / V2 36 m  / V7 113 m
    {  1,     16,     2,       4 },     //  3   V16 46 m / V2 80 m  / V4 122 m
    {  3,     16,     1,       2 },     //  3   V16 68 m / V1 26 m  / V2 100 m
    {  9,      7,     8,       4 },     //  2   V7 78 m  / V8 40 m  / V4 92 m   (trunk via V7: GW link 100 m, not 128 m)
    { 10,      9,     8,       7 },     //  3   V9 55 m  / V8 94 m  / V7 132 m
    { 11,      9,    10,       8 },     //  3   V9 103 m / V10 48 m / V8 141 m
    { 12,     11,    10,       9 },     //  4   V11 35 m / V10 82 m / V9 137 m
    { 13,     11,    12,      10 },     //  4   V11 69 m / V12 34 m / V10 116 m
    { 15,     12,    13,      11 },     //  5   V12 69 m / V13 78 m / V11 84 m
    { 14,     13,    12,      15 },     //  5   V13 60 m / V12 94 m / V15 111 m
};
static const uint8_t SR_COUNT = sizeof(SR_TABLE) / sizeof(SR_TABLE[0]);

// Route weights: parent links are preferred over backup links.
#define SR_W_PARENT  10
#define SR_W_BACKUP  14

// ==================================================================================
//  Helpers (plain C++, used by gateway and nodes). Index 0 = gateway, 1..SR_MAX_ID = valves.
// ==================================================================================
static inline uint8_t srIdx(uint8_t id) { return id == SR_GW ? 0 : (id >= 1 && id <= SR_MAX_ID ? id : 255); }
static inline uint8_t srId(uint8_t ix)  { return ix == 0 ? SR_GW : ix; }
static inline uint32_t srBit(uint8_t id) { return (id >= 1 && id <= SR_MAX_ID) ? (1UL << id) : 0; }

static const SrEntry* srEntry(uint8_t vid) {
    for (uint8_t i = 0; i < SR_COUNT; i++) if (SR_TABLE[i].vid == vid) return &SR_TABLE[i];
    return nullptr;
}
static inline bool srKnown(uint8_t vid) { return srEntry(vid) != nullptr; }

// Uplinks of a node in order parent, backup1, backup2 (0 entries skipped). Returns count.
static uint8_t srUplinks(uint8_t vid, uint8_t out[3]) {
    const SrEntry* e = srEntry(vid);
    uint8_t n = 0;
    if (!e) return 0;
    const uint8_t c[3] = { e->parent, e->backup1, e->backup2 };
    for (uint8_t k = 0; k < 3; k++) if (c[k]) out[n++] = c[k];
    return n;
}

// Weight of the static link a–b (ids, SR_GW allowed), 0 if the table has no such link.
static int srLinkWeight(uint8_t a, uint8_t b) {
    if (a == b) return 0;
    const SrEntry* ea = (a == SR_GW) ? nullptr : srEntry(a);
    const SrEntry* eb = (b == SR_GW) ? nullptr : srEntry(b);
    int w = 0;
    if (ea) {
        if (ea->parent == b) w = SR_W_PARENT;
        else if (ea->backup1 == b || ea->backup2 == b) w = SR_W_BACKUP;
    }
    if (eb) {
        if (eb->parent == a) w = SR_W_PARENT;
        else if (!w && (eb->backup1 == a || eb->backup2 == a)) w = SR_W_BACKUP;
    }
    return w;
}
static inline bool srLinked(uint8_t a, uint8_t b) { return srLinkWeight(a, b) > 0; }

// Hops from the gateway along parent links, -1 if broken / loop.
static int srLevel(uint8_t vid) {
    int hops = 0;
    uint8_t v = vid;
    while (v != SR_GW) {
        const SrEntry* e = srEntry(v);
        if (!e || ++hops > SR_MAXLEN) return -1;
        v = e->parent;
    }
    return hops;
}

// The normal (parent-chain) route gateway -> target: path = hops after the gateway, ending
// with target. Returns false if the target is not in the table or its chain is broken.
static bool srParentPath(uint8_t target, uint8_t* path, uint8_t& len) {
    uint8_t rev[SR_MAXLEN]; uint8_t n = 0;
    uint8_t v = target;
    while (v != SR_GW) {
        const SrEntry* e = srEntry(v);
        if (!e || n >= SR_MAXLEN) return false;
        rev[n++] = v;
        v = e->parent;
    }
    len = n;
    for (uint8_t i = 0; i < n; i++) path[i] = rev[n - 1 - i];
    return n > 0;
}

// Normal route upward node -> gateway along parents: path = hops after `from`, ending with SR_GW.
static bool srUpPath(uint8_t from, uint8_t* path, uint8_t& len) {
    uint8_t n = 0;
    uint8_t v = from;
    while (v != SR_GW) {
        const SrEntry* e = srEntry(v);
        if (!e || n >= SR_MAXLEN + 1) return false;
        v = e->parent;
        path[n++] = v;
    }
    len = n;
    return n > 0;
}

// Lowest-weight route on the static links from `from` to `to` (ids, SR_GW allowed).
//   avoid     bit mask of valve ids that must not be used as relays (never applied to `to`)
//   banFirst  a node that must not be the FIRST hop (the link that just failed), 0 = none
// path = hops after `from`, ending with `to`. Returns total weight, or -1 if none.
static int srFindPath(uint8_t from, uint8_t to, uint32_t avoid, uint8_t banFirst,
                      uint8_t* path, uint8_t& len) {
    const uint8_t N = SR_MAX_ID + 1;
    uint8_t s = srIdx(from), t = srIdx(to);
    if (s == 255 || t == 255 || s == t) return -1;
    int dist[N]; int prev[N]; bool done[N];
    for (uint8_t i = 0; i < N; i++) { dist[i] = 0x7FFFFFFF; prev[i] = -1; done[i] = false; }
    dist[s] = 0;
    for (;;) {
        int u = -1;
        for (uint8_t i = 0; i < N; i++)
            if (!done[i] && dist[i] != 0x7FFFFFFF && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0 || u == t) break;
        done[u] = true;
        for (uint8_t v = 0; v < N; v++) {
            if (done[v] || v == u) continue;
            uint8_t vid = srId(v);
            if (v != t && (avoid & srBit(vid))) continue;
            if (v != t && vid == SR_GW) continue;     // the gateway never relays: only a start or an end
            if (u == s && banFirst && vid == banFirst) continue;
            if (v == s) continue;
            int w = srLinkWeight(srId((uint8_t)u), vid);
            if (w <= 0) continue;
            if (dist[u] + w < dist[v]) { dist[v] = dist[u] + w; prev[v] = u; }
        }
    }
    if (dist[t] == 0x7FFFFFFF) return -1;
    uint8_t rev[SR_MAXLEN + 1]; uint8_t n = 0;
    for (int v = t; v != s; v = prev[v]) {
        if (v < 0 || n > SR_MAXLEN) return -1;
        rev[n++] = srId((uint8_t)v);
    }
    len = n;
    for (uint8_t i = 0; i < n; i++) path[i] = rev[n - 1 - i];
    return dist[t];
}

// Checks the table. Writes the first problems into err (may be empty). Returns error count.
static int srValidate(char* err, size_t sz) {
    int errors = 0; size_t o = 0;
    if (sz) err[0] = 0;
#define SR_ERR(...) do { errors++; if (o < sz) o += snprintf(err + o, sz - o, __VA_ARGS__); } while (0)
    for (uint8_t i = 0; i < SR_COUNT; i++) {
        const SrEntry& e = SR_TABLE[i];
        if (e.vid < 1 || e.vid > SR_MAX_ID) { SR_ERR("V%u: VId out of range 1..%u; ", e.vid, SR_MAX_ID); continue; }
        for (uint8_t j = i + 1; j < SR_COUNT; j++)
            if (SR_TABLE[j].vid == e.vid) SR_ERR("V%u listed twice; ", e.vid);
        const uint8_t c[3] = { e.parent, e.backup1, e.backup2 };
        if (!e.parent) SR_ERR("V%u: no parent; ", e.vid);
        for (uint8_t k = 0; k < 3; k++) {
            if (!c[k]) continue;
            if (c[k] == e.vid) SR_ERR("V%u: points to itself; ", e.vid);
            if (c[k] != SR_GW && !srKnown(c[k])) SR_ERR("V%u: uses V%u which is not in the table; ", e.vid, c[k]);
            for (uint8_t m = k + 1; m < 3; m++) if (c[m] && c[m] == c[k]) SR_ERR("V%u: V%u used twice; ", e.vid, c[k]);
        }
        int lv = srLevel(e.vid);
        if (lv < 0) { SR_ERR("V%u: parent chain does not reach the gateway (loop?); ", e.vid); continue; }
        for (uint8_t k = 1; k < 3; k++) {
            if (!c[k] || c[k] == SR_GW) continue;
            int lb = srLevel(c[k]);
            if (lb > lv) SR_ERR("V%u: backup V%u is further from the gateway (%d hops > %d); ", e.vid, c[k], lb, lv);
        }
    }
#undef SR_ERR
    return errors;
}

// "GW>8>9>11" style text of a gateway route (path = hops after the gateway).
static void srPathText(const uint8_t* path, uint8_t len, char* out, size_t sz, bool fromGw = true) {
    size_t o = fromGw ? (size_t)snprintf(out, sz, "GW") : 0;
    if (!fromGw && sz) out[0] = 0;
    for (uint8_t i = 0; i < len && o < sz; i++) {
        if (path[i] == SR_GW) o += snprintf(out + o, sz - o, "%sGW", o ? ">" : "");
        else                  o += snprintf(out + o, sz - o, "%s%u", o ? ">" : "", path[i]);
    }
}
