// Preferred neighbours: the "N" entries of the device config.
//
// The SDK's radio interrupt hands every received frame to the Zigbee stack
// together with its signal level, and the stack turns that level into the
// cost of the link. mac_phy.c is compiled with
// -Dzb_macDataRecvHandler=route_pref_recv_hook (see sdk.mk), so every frame
// passes through here first. Frames sent by a preferred neighbour are
// reported as strong, which makes the stack route through that neighbour.
//
// ponytail: prefer only. Add an "avoid" list (report -99 dBm) if preferring
// turns out not to be enough.

#ifndef ROUTE_PREF_SELFTEST
#pragma pack(push, 1)
#include "tl_common.h"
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
#define _attribute_ram_code_
#define ZB_RADION_PKT_RSSI_GET(p)    ((p)[(p)[0] + 2])
#endif

void zb_macDataRecvHandler(u8 *rxBuf, u8 *data, u8 len, u8 ackPkt,
                           u32 timestamp, s8 rssi);
u8 tl_zbMacHdrSize(u16 frameCtrl);

#define ROUTE_PREF_MAX      4

// Level reported for a preferred neighbour. On the 8258 -50 dBm is LQI 148,
// which is link cost 1 (ZB_LQI_TO_PATH_COST in the SDK's drv_radio.h).
#define ROUTE_PREF_RSSI     (-50)

#define NWK_ADDR_UNKNOWN    0xFFFE

static struct {
    u8  ieee[8]; // least significant byte first, as in the frame
    u8  len;     // how many of those bytes were given
    u16 nwk;     // short address, learnt from the neighbour's own frames
} pref[ROUTE_PREF_MAX];
static u8 pref_cnt;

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

            for (u8 i = 0; i < pref_cnt; i++) {
                if (pref[i].nwk == src) {
                    rssi = ROUTE_PREF_RSSI;
                    // Same value in the buffer, in case the stack reads it
                    // from there.
                    ZB_RADION_PKT_RSSI_GET(rxBuf) = (u8)(ROUTE_PREF_RSSI + 110);
                    break;
                }
            }
        }
    }
    zb_macDataRecvHandler(rxBuf, data, len, ackPkt, timestamp, rssi);
}

#ifdef ROUTE_PREF_SELFTEST
static s8 got_rssi;
static int calls;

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
    route_pref_recv_hook(buf, d, len, ack, 0, -87);
    assert(buf[102] == (got_rssi == -87 ? 23 : ROUTE_PREF_RSSI + 110));
    return(got_rssi);
}

int main(void) {
    // a4:c1:38:92:42:b1:a6:fc and a4:c1:38:11:22:33:44:55 on air
    const u8 a[8] = { 0xfc, 0xa6, 0xb1, 0x42, 0x92, 0x38, 0xc1, 0xa4 };
    const u8 b[8] = { 0x55, 0x44, 0x33, 0x22, 0x11, 0x38, 0xc1, 0xa4 };

    assert(rx(0x1234, 0x1234, a, 0) == -87);  // nothing configured
    route_pref_add("b1a6f");                  // odd number of digits
    route_pref_add("fc");                     // too short
    route_pref_add("zz");                     // not hex
    assert(pref_cnt == 0);
    route_pref_add("B1a6fc");                 // last three bytes of a
    assert(pref_cnt == 1);

    assert(rx(0x1234, 0x1234, 0, 0) == -87);  // address not known yet
    assert(rx(0x9999, 0x1234, a, 0) == -87);  // relayed by someone else
    assert(rx(0x1234, 0x1234, 0, 0) == -87);  // ...and nothing was learnt
    assert(rx(0x1234, 0x1234, a, 0) == ROUTE_PREF_RSSI); // own frame: learnt
    assert(rx(0x1234, 0x7777, 0, 0) == ROUTE_PREF_RSSI); // it relays a frame
    assert(rx(0x4321, 0x4321, b, 0) == -87);  // another neighbour
    assert(rx(0x1234, 0x1234, 0, 1) == -87);  // ACK frames pass untouched

    assert(rx(0x5678, 0x5678, a, 0) == ROUTE_PREF_RSSI); // re-paired: new address
    assert(rx(0x1234, 0x1234, 0, 0) == -87);  // the old address is forgotten

    route_pref_add("a4c138112233445500");     // more than 8 bytes
    assert(pref_cnt == 1);
    route_pref_add("a4c1381122334455");       // the whole address of b
    assert(rx(0x4321, 0x4321, b, 0) == ROUTE_PREF_RSSI);
    route_pref_add("0001"); route_pref_add("0002"); route_pref_add("0003");
    assert(pref_cnt == ROUTE_PREF_MAX);       // list is full, extra ignored

    assert(calls == 11);                      // every frame reached the stack
    printf("route_pref self-test passed\n");
    return(0);
}
#endif
