// Listed neighbours: the "N" entries of the device config.
//
// The SDK's radio interrupt hands every received frame to the Zigbee stack
// together with its signal level, and the stack turns that level into the
// cost of the link. mac_phy.c is compiled with
// -Dzb_macDataRecvHandler=route_pref_recv_hook (see sdk.mk), so every frame
// passes through here first.
//
// A device with N entries routes only through the neighbours it lists. Their
// frames are reported as strong, everyone else's as too weak to be taken as a
// neighbour, and routers the stack already had in its table are removed from
// it (route_pref_task). Reporting the listed ones as strong was not enough:
// a link costs 7 at most, so one hop that barely works still beats a chain
// of good ones.
//
// When no listed neighbour has been heard for ROUTE_PREF_ALONE_MIN minutes,
// or the device has no network yet, everyone is accepted again, so a wrong
// list cannot cut a device off.

#ifndef ROUTE_PREF_SELFTEST
#pragma pack(push, 1)
#include "tl_common.h"
#include "zb_common.h"
#pragma pack(pop)
#else
// Host build of the self-test: cc -DROUTE_PREF_SELFTEST mac_recv_hook.c
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef unsigned char    u8;
typedef unsigned short   u16;
typedef unsigned int     u32;
typedef signed char      s8;
typedef u8               addrExt_t[8];
typedef struct {
    u8 deviceType;
    u8 relationship;
} tl_zb_normal_neighbor_entry_t;
#define _attribute_ram_code_
#define ZB_RADION_PKT_RSSI_GET(p)    ((p)[(p)[0] + 2])
#define NWK_DEVICE_TYPE_ROUTER       1
#define NWK_DEVICE_TYPE_ED           2
#define NEIGHBOR_IS_PARENT           0
#define NEIGHBOR_IS_CHILD            1
#define NEIGHBOR_IS_SIBLING          2
#define NEIGHBOR_IS_NONE_OF_ABOVE    3
u32 clock_time(void);
u32 clock_time_exceed(u32 ref, u32 span_us);
addrExt_t *tl_zbExtAddrPtrByShortAddr(u16 shortAddr);
tl_zb_normal_neighbor_entry_t *nwk_neTblGetByShortAddr(u16 shortAddr);
void tl_zbNeighborTableDelete(tl_zb_normal_neighbor_entry_t *entry);
#endif

void zb_macDataRecvHandler(u8 *rxBuf, u8 *data, u8 len, u8 ackPkt,
                           u32 timestamp, s8 rssi);
u8 tl_zbMacHdrSize(u16 frameCtrl);

#define ROUTE_PREF_MAX           6

// Level reported for a listed neighbour. On the 8258 -50 dBm is LQI 148,
// which is link cost 1 (ZB_LQI_TO_PATH_COST in the SDK's drv_radio.h).
#define ROUTE_PREF_RSSI          (-50)

// Level reported for everyone else: LQI 3, which is below
// NWK_NEIGHBORTBL_ADD_LQITHRESHOLD (see hal/zigbee_network.c).
#define ROUTE_PREF_OTHER_RSSI    (-98)

// Minutes without a listed neighbour before everyone is accepted again.
#define ROUTE_PREF_ALONE_MIN     5

#define NWK_ADDR_UNKNOWN         0xFFFE

static struct {
    u8  ieee[8]; // least significant byte first, as in the frame
    u8  len;     // how many of those bytes were given
    u16 nwk;     // short address, learnt from the neighbour's own frames
} pref[ROUTE_PREF_MAX];
static u8  pref_cnt;
static u8  alone_min;   // whole minutes since a listed neighbour was heard
static u32 alone_since; // clock_time() when the current minute started
// A sender that is not listed, left by the hook for route_pref_task().
static volatile u16 other_seen = NWK_ADDR_UNKNOWN;

static int hex_val(char c) {
    if (c >= '0' && c <= '9')
        return(c - '0');
    if (c >= 'a' && c <= 'f')
        return(c - 'a' + 10);
    if (c >= 'A' && c <= 'F')
        return(c - 'A' + 10);
    return(-1);
}

// hex: the last 2 to 8 bytes of the neighbour's IEEE address, written the way
// Home Assistant and Zigbee2MQTT show it, without colons (e.g. "92b1a6fc").
void route_pref_add(const char *hex) {
    u8 digits = 0;

    while (digits <= 16 && hex_val(hex[digits]) >= 0) {
        digits++;
    }
    if (pref_cnt >= ROUTE_PREF_MAX || digits < 4 || digits > 16 ||
        (digits & 1)) {
        return;
    }
    u8 len = digits / 2;
    for (u8 i = 0; i < len; i++) {
        // The text is most significant byte first, the frame the other way.
        const char *p = hex + digits - 2 * (i + 1);
        pref[pref_cnt].ieee[i] = (u8)((hex_val(p[0]) << 4) | hex_val(p[1]));
    }
    pref[pref_cnt].len = len;
    pref[pref_cnt].nwk = NWK_ADDR_UNKNOWN;
    pref_cnt++;
}

// The device has no network yet: accept everyone until a listed neighbour is
// heard, otherwise it could only ever join through one of them.
void route_pref_relax(void) {
    alone_min = ROUTE_PREF_ALONE_MIN;
}

// Main loop. The neighbour table cannot be touched from the radio interrupt,
// so the hook leaves the sender's address in other_seen.
void route_pref_task(void) {
    u16 addr = other_seen;

    if (addr == NWK_ADDR_UNKNOWN) {
        return;
    }
    other_seen = NWK_ADDR_UNKNOWN;

    // A listed neighbour the hook has not recognised yet: the stack keeps its
    // addresses across a restart, the hook does not.
    addrExt_t *ext = tl_zbExtAddrPtrByShortAddr(addr);
    if (ext) {
        for (u8 i = 0; i < pref_cnt; i++) {
            if (!memcmp(*ext, pref[i].ieee, pref[i].len)) {
                pref[i].nwk = addr;
                return;
            }
        }
    }

    // Children stay: an end device has no other way in, and a router joining
    // through this device is still waiting for its key.
    tl_zb_normal_neighbor_entry_t *e = nwk_neTblGetByShortAddr(addr);
    if (e && e->deviceType != NWK_DEVICE_TYPE_ED &&
        (e->relationship == NEIGHBOR_IS_PARENT ||
         e->relationship == NEIGHBOR_IS_SIBLING ||
         e->relationship == NEIGHBOR_IS_NONE_OF_ABOVE)) {
        tl_zbNeighborTableDelete(e);
    }
}

_attribute_ram_code_
void route_pref_recv_hook(u8 *rxBuf, u8 *data, u8 len, u8 ackPkt,
                          u32 timestamp, s8 rssi) {
    // Only frames with a 16-bit sender address matter (ACKs carry none).
    if (pref_cnt && !ackPkt && len >= 7 && (data[1] & 0xC0) == 0x80) {
        u8 hdr = tl_zbMacHdrSize((u16)(data[0] | (data[1] << 8)));
        if (hdr >= 7 && hdr <= len) {
            // The sender address is the last field of the MAC header.
            u16 src  = (u16)(data[hdr - 2] | (data[hdr - 1] << 8));
            u8 *nwk  = data + hdr;
            u8  left = len - hdr;

            // Learn a neighbour's short address from a Zigbee PRO frame it
            // originated itself with its IEEE address in the network header.
            // Every router sends one such frame (link status) each 15 s, so a
            // neighbour that was re-paired is picked up again by itself.
            if ((data[0] & 0x07) == 0x01 && left >= 16) {
                u16 nfc = (u16)(nwk[0] | (nwk[1] << 8));
                u8  off = (nfc & 0x0800) ? 16 : 8; // destination IEEE first
                if ((nfc & 0x103C) == 0x1008 &&
                    (u16)(nwk[4] | (nwk[5] << 8)) == src &&
                    left >= off + 8) {
                    for (u8 i = 0; i < pref_cnt; i++) {
                        u8 j = 0;
                        while (j < pref[i].len &&
                               nwk[off + j] == pref[i].ieee[j]) {
                            j++;
                        }
                        if (j == pref[i].len) {
                            pref[i].nwk = src;
                        }
                    }
                }
            }

            u8 listed = 0;
            for (u8 i = 0; i < pref_cnt; i++) {
                if (pref[i].nwk == src) {
                    listed = 1;
                    break;
                }
            }
            if (listed) {
                rssi        = ROUTE_PREF_RSSI;
                alone_min   = 0;
                alone_since = clock_time();
            } else {
                if (alone_min < ROUTE_PREF_ALONE_MIN &&
                    clock_time_exceed(alone_since, 60 * 1000 * 1000)) {
                    alone_min++;
                    alone_since = clock_time();
                }
                if (alone_min < ROUTE_PREF_ALONE_MIN) {
                    rssi       = ROUTE_PREF_OTHER_RSSI;
                    other_seen = src;
                }
            }
            // Same value in the buffer, in case the stack reads it from there.
            ZB_RADION_PKT_RSSI_GET(rxBuf) = (u8)(rssi + 110);
        }
    }
    zb_macDataRecvHandler(rxBuf, data, len, ackPkt, timestamp, rssi);
}

#ifdef ROUTE_PREF_SELFTEST
static s8 got_rssi;
static int calls, sent, deleted;
static u32 now_us;
static addrExt_t map_ext;
static u16 map_addr = 0xFFFF, nb_addr = 0xFFFF;
static tl_zb_normal_neighbor_entry_t nb;

void zb_macDataRecvHandler(u8 *rxBuf, u8 *data, u8 len, u8 ackPkt,
                           u32 timestamp, s8 rssi) {
    (void)rxBuf; (void)data; (void)len; (void)ackPkt; (void)timestamp;
    got_rssi = rssi;
    calls++;
}

// FCF, sequence, destination PAN + short, source short (PAN compressed)
u8 tl_zbMacHdrSize(u16 frameCtrl) {
    (void)frameCtrl;
    return(9);
}

u32 clock_time(void) {
    return(now_us);
}

u32 clock_time_exceed(u32 ref, u32 span_us) {
    return((u32)(now_us - ref) > span_us);
}

// The stack's address map and neighbour table, one entry each.
addrExt_t *tl_zbExtAddrPtrByShortAddr(u16 shortAddr) {
    return(shortAddr == map_addr ? &map_ext : 0);
}

tl_zb_normal_neighbor_entry_t *nwk_neTblGetByShortAddr(u16 shortAddr) {
    return(shortAddr == nb_addr ? &nb : 0);
}

void tl_zbNeighborTableDelete(tl_zb_normal_neighbor_entry_t *entry) {
    (void)entry;
    deleted++;
}

// One received frame: MAC sender, network-layer sender and (optionally) the
// network-layer sender's IEEE address, least significant byte first.
static s8 rx(u16 mac_src, u16 nwk_src, const u8 *ieee, u8 ack) {
    u8  buf[128] = { 0 };
    u8 *d = buf + 5;
    u8  len = 9 + 8 + (ieee ? 8 : 0) + 4;

    buf[0] = 100;
    buf[102] = 23;                       // raw level byte
    d[0] = 0x61; d[1] = 0x88;            // data frame, short addresses
    d[7] = mac_src & 0xFF; d[8] = mac_src >> 8;
    d[9] = 0x08; d[10] = ieee ? 0x10 : 0x00; // Zigbee PRO, IEEE source flag
    d[13] = nwk_src & 0xFF; d[14] = nwk_src >> 8;
    if (ieee)
        memcpy(d + 17, ieee, 8);
    if (ack) {
        d[0] = 0x02; d[1] = 0x00; len = 3;
    }
    sent++;
    route_pref_recv_hook(buf, d, len, ack, 0, -87);
    assert(buf[102] == (u8)(got_rssi + 110));
    return(got_rssi);
}

int main(void) {
    // a4:c1:38:92:42:b1:a6:fc and a4:c1:38:11:22:33:44:55 on air
    const u8 a[8] = { 0xfc, 0xa6, 0xb1, 0x42, 0x92, 0x38, 0xc1, 0xa4 };
    const u8 b[8] = { 0x55, 0x44, 0x33, 0x22, 0x11, 0x38, 0xc1, 0xa4 };

    assert(rx(0x1234, 0x1234, a, 0) == -87);  // no list: nothing is changed
    route_pref_add("b1a6f");                  // odd number of digits
    route_pref_add("fc");                     // too short
    route_pref_add("zz");                     // not hex
    assert(pref_cnt == 0);
    route_pref_add("B1a6fc");                 // last three bytes of a
    assert(pref_cnt == 1);

    assert(rx(0x1234, 0x1234, 0, 0) == ROUTE_PREF_OTHER_RSSI); // not known yet
    assert(rx(0x9999, 0x1234, a, 0) == ROUTE_PREF_OTHER_RSSI); // relayed by another
    assert(rx(0x1234, 0x1234, 0, 0) == ROUTE_PREF_OTHER_RSSI); // ...nothing learnt
    assert(rx(0x1234, 0x1234, a, 0) == ROUTE_PREF_RSSI); // own frame: learnt
    assert(rx(0x1234, 0x7777, 0, 0) == ROUTE_PREF_RSSI); // it relays a frame
    assert(rx(0x4321, 0x4321, b, 0) == ROUTE_PREF_OTHER_RSSI); // not listed
    assert(rx(0x1234, 0x1234, 0, 1) == -87);  // ACK frames pass untouched

    assert(rx(0x5678, 0x5678, a, 0) == ROUTE_PREF_RSSI); // re-paired: new address
    assert(rx(0x1234, 0x1234, 0, 0) == ROUTE_PREF_OTHER_RSSI); // old one forgotten

    route_pref_add("a4c138112233445500");     // more than 8 bytes
    assert(pref_cnt == 1);
    route_pref_add("a4c1381122334455");       // the whole address of b
    assert(rx(0x4321, 0x4321, b, 0) == ROUTE_PREF_RSSI);
    route_pref_add("0001"); route_pref_add("0002"); route_pref_add("0003");
    route_pref_add("0004"); route_pref_add("0005");
    assert(pref_cnt == ROUTE_PREF_MAX);       // list is full, extra ignored

    // No listed neighbour for ROUTE_PREF_ALONE_MIN minutes.
    for (u8 i = 1; i < ROUTE_PREF_ALONE_MIN; i++) {
        now_us += 61 * 1000 * 1000;
        assert(rx(0x9999, 0x9999, 0, 0) == ROUTE_PREF_OTHER_RSSI);
    }
    now_us += 61 * 1000 * 1000;
    assert(rx(0x9999, 0x9999, 0, 0) == -87);  // everyone is accepted again
    assert(rx(0x4321, 0x4321, 0, 0) == ROUTE_PREF_RSSI); // a listed one is back
    assert(rx(0x9999, 0x9999, 0, 0) == ROUTE_PREF_OTHER_RSSI);

    route_pref_relax();                       // started without a network
    assert(rx(0x9999, 0x9999, 0, 0) == -87);
    assert(rx(0x4321, 0x4321, 0, 0) == ROUTE_PREF_RSSI);

    // Neighbour table: a router that is not listed is removed...
    assert(rx(0x9999, 0x9999, 0, 0) == ROUTE_PREF_OTHER_RSSI);
    nb_addr         = 0x9999;
    nb.deviceType   = NWK_DEVICE_TYPE_ROUTER;
    nb.relationship = NEIGHBOR_IS_SIBLING;
    route_pref_task();
    assert(deleted == 1);
    route_pref_task();                        // nothing left to do
    assert(deleted == 1);
    // ...an end device and a router joining through this device are kept...
    nb.deviceType   = NWK_DEVICE_TYPE_ED;
    nb.relationship = NEIGHBOR_IS_CHILD;
    rx(0x9999, 0x9999, 0, 0);
    route_pref_task();
    nb.deviceType = NWK_DEVICE_TYPE_ROUTER;
    rx(0x9999, 0x9999, 0, 0);
    route_pref_task();
    assert(deleted == 1);
    // ...and a listed one the stack already knows is recognised at once.
    map_addr        = nb_addr = 0x2222;       // the "0001" entry
    map_ext[0]      = 0x01;
    nb.relationship = NEIGHBOR_IS_SIBLING;
    assert(rx(0x2222, 0x2222, 0, 0) == ROUTE_PREF_OTHER_RSSI);
    route_pref_task();
    assert(deleted == 1);
    assert(rx(0x2222, 0x2222, 0, 0) == ROUTE_PREF_RSSI);

    assert(calls == sent);                    // every frame reached the stack
    printf("route_pref self-test passed\n");
    return(0);
}
#endif
