/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/* WMI control protocol reference: Linux ath11k/wmi.c and hw.c.
 * Copyright (c) 2018-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries. */
#include "wcn_wmi.h"
#include "wcn_wmi_proto.h"
#include "wcn_htc.h"
#include "wcn_dp.h"
#include "wcn_sta.h"
#include "wcn_util.h"
#include <ewoksys/kernel_tic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static struct {
    unsigned service_ready, ext_ready, ext2_ready, init_sent, ready, failed, hw_mode_sent, idle_ps_sent;
    unsigned chains, vht5, nss160, events, bad, memory_requests;
    struct wcn_he_caps he5;
    unsigned vdev_sent, channels_sent, scan_pending, scan_active, scan_done;
    unsigned scan_id, scan_reason, scan_events, management_rx, ap_count;
    unsigned scan_cancelling, scan_timedout,country_state,country_seen,country_mask,country_sent;
    uint64_t country_deadline;
    /* Last time the radio was reconfigured (READY / hw-mode / country applied);
     * the data path waits WCN_RADIO_SETTLE_MS past it. */
    uint64_t radio_ms;
    uint8_t mac[6];
    uint64_t deadline;
    uint64_t scan_deadline;
    unsigned extra_mac_count, extra_mac_valid;
    uint8_t extra_mac[6];
    /* Firmware capability evidence for the spectral (FFT) data path: the
     * service bitmap from SERVICE_READY and the direct-buffer ring caps from
     * SERVICE_READY_EXT. Read-only; nothing here changes controller behavior. */
    uint32_t svc[32];
    unsigned svc_words, svc_logged;
    struct { unsigned pdev,module,min_elem,min_buf_sz,min_buf_align; } dbring[4];
    unsigned dbring_count, dbring_seen;
    unsigned probe_on, scan_assoc;
    struct wcn_bss ap[64];
    struct {
        unsigned count, valid, max_bw5;
        struct { unsigned start,end,power,flags,bw; } rule[32];
    } reg[2];
} f;
static uint8_t permanent_mac[6];
static int permanent_mac_valid;
static uint64_t hardware_seed;
static int hardware_seed_valid;
/* Explicit local regulatory setting survives controller recovery. Default 00
 * remains unchanged unless a country is provisioned or requested by root. */
static char country[3];
static int country_valid(const char *p) { return p && p[0]>='A' && p[0]<='Z' && p[1]>='A' && p[1]<='Z' && !p[2]; }
static int country_load(void) {
    FILE *fp=fopen("/etc/wlan.country","r");if (!fp) return 0;
    /* Treat the file as a small text setting: accept the usual LF/CRLF and
     * harmless trailing blank lines produced by editors. */
    char value[16]={0};
    unsigned n=fread(value,1,sizeof(value)-1,fp);
    int extra=fgetc(fp);fclose(fp);
    if (extra!=EOF) return -1;
    unsigned begin=0,end=n;
    while (begin<end && (value[begin]==' ' || value[begin]=='\t' ||
                         value[begin]=='\r' || value[begin]=='\n')) begin++;
    while (end>begin && (value[end-1]==' ' || value[end-1]=='\t' ||
                         value[end-1]=='\r' || value[end-1]=='\n')) end--;
    if (end-begin!=2) return -1;
    char alpha[3]={value[begin],value[begin+1],0};
    if (!country_valid(alpha)) return -1;
    memcpy(country,alpha,3);return 0;
}
int wcn_wmi_country(const char *alpha2) {
    if (!country_valid(alpha2) || !f.ready || f.failed || wcn_sta_busy() || f.scan_pending || f.scan_active || f.scan_cancelling || f.country_state) return -1;
    memcpy(country,alpha2,3);f.country_state=1;return 0;
}
static const unsigned scan_freqs[] = {
    2412,2417,2422,2427,2432,2437,2442,2447,2452,2457,2462,
    5180,5200,5220,5240
};
#define SCAN_CHANNELS (sizeof(scan_freqs)/sizeof(scan_freqs[0]))
/* Quiet period between the last radio reconfiguration and the RXDMA/REO ring
 * install. Firmware-owned rings installed earlier are accepted and never armed. */
#define WCN_RADIO_SETTLE_MS 1500u
static unsigned get16(const uint8_t *p) { return p[0] | ((unsigned)p[1] << 8); }
static uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p+2) << 16); }
static uint32_t tlv(unsigned tag, unsigned bytes) { return tag << 16 | bytes; }

/* HE extension bodies exclude the extension ID. Validate variable MCS maps
 * and PPE bits before exposing any capability to association. */
static int he_capability(struct wcn_he_caps *cap,const uint8_t *p,unsigned n) {
    memset(cap,0,sizeof(*cap));
    if (n<21) return -1;
    unsigned maps=4+((p[6]&8) ? 4:0)+((p[6]&16) ? 4:0),off=17+maps,ppe=0;
    if (n<off) return -1;
    if (p[12]&128) {
        if (n==off) return -1;
        unsigned ru=(p[off]>>3)&15;
        if (!ru) return -1;
        ppe=(7+6*((p[off]&7)+1)*__builtin_popcount(ru)+7)/8;
        if (n-off<ppe) return -1;
    }
    memcpy(cap->mac,p,6);memcpy(cap->phy,p+6,11);
    memset(cap->mcs,255,sizeof(cap->mcs));memcpy(cap->mcs,p+17,4);
    unsigned pos=21;
    if (p[6]&8) { memcpy(cap->mcs+4,p+pos,4);pos+=4; }
    if (p[6]&16) memcpy(cap->mcs+8,p+pos,4);
    if (ppe) memcpy(cap->ppe,p+off,ppe);
    cap->present=1;return 0;
}
static int he_operation(const uint8_t *p,unsigned n) {
    if (n<6) return -1;
    unsigned flags=get32(p)&0xffffff,need=6;
    if (flags&(1u<<14)) need+=3;
    if (flags&(1u<<15)) need++;
    if (flags&(1u<<17)) need+=5;
    return n>=need ? 0:-1;
}
/* Return 1 only for a complete HE negotiation; 0 means absent and -1 invalid. */
int wcn_wmi_parse_he(const uint8_t *ies,unsigned bytes,struct wcn_he_caps *cap,uint8_t operation[6]) {
    unsigned seen=0;
    memset(cap,0,sizeof(*cap));memset(operation,0,6);
    for (unsigned pos=0;pos<bytes;) {
        if (bytes-pos<2 || ies[pos+1]>bytes-pos-2) goto invalid;
        unsigned len=ies[pos+1];const uint8_t *p=ies+pos+2;
        if (ies[pos]==255 && len && p[0]==35) {
            if ((seen&1) || he_capability(cap,p+1,len-1)) goto invalid;
            seen|=1;
        }
        if (ies[pos]==255 && len && p[0]==36) {
            if ((seen&2) || he_operation(p+1,len-1)) goto invalid;
            memcpy(operation,p+1,6);seen|=2;
        }
        pos+=2+len;
    }
    return seen==3;
invalid:
    memset(cap,0,sizeof(*cap));memset(operation,0,6);return -1;
}

/* Optional persistent station address, provisioned outside the driver image.
 * Some modules report a generated firmware fallback address on every start. */
static int station_mac(uint8_t mac[6]) {
    FILE *fp=fopen("/etc/wlan.mac","r");
    if (!fp) return 0; /* no host override; keep the WMI value */
    char text[20]={0};unsigned n=fread(text,1,sizeof(text)-1,fp);
    int extra=fgetc(fp);fclose(fp);
    if (extra!=EOF || (n!=17 && (n!=18 || text[17]!='\n'))) return -1;
    uint8_t value[6];unsigned any=0;
    for (unsigned i=0;i<6;i++) {
        unsigned v=0;
        for (unsigned j=0;j<2;j++) {
            char c=text[i*3+j];unsigned x;
            if (c>='0' && c<='9') x=c-'0';else if (c>='a' && c<='f') x=c-'a'+10;
            else if (c>='A' && c<='F') x=c-'A'+10;else return -1;
            v=v*16+x;
        }
        if (i<5 && text[i*3+2]!=':') return -1;
        value[i]=v;any|=v;
    }
    if (!any || (value[0]&1)) return -1;
    memcpy(mac,value,6);return 1;
}

void wcn_wmi_set_permanent_mac(const uint8_t mac[6]) {
    if (mac) {
        memcpy(permanent_mac, mac, sizeof(permanent_mac));
        permanent_mac_valid = 1;
    } else {
        memset(permanent_mac, 0, sizeof(permanent_mac));
        permanent_mac_valid = 0;
    }
}

void wcn_wmi_set_hardware_seed(uint64_t seed) {
    hardware_seed=seed;
    hardware_seed_valid=seed != 0;
}

/* Qualcomm's fallback identity is recognizable by its test OUI.  It is
 * valid enough for the firmware to boot, but it is regenerated on every cold
 * start when the module/host has no provisioned permanent address. */
static int generated_wmi_mac(const uint8_t mac[6]) {
    return mac[0] == 0x00 && mac[1] == 0x03 && mac[2] == 0x7f;
}

static uint64_t mac_mix64(uint64_t x) {
    x ^= x >> 30; x *= UINT64_C(0xbf58476d1ce4e5b9);
    x ^= x >> 27; x *= UINT64_C(0x94d049bb133111eb);
    return x ^ (x >> 31);
}

static void mac_from_hardware_seed(uint64_t seed, uint8_t mac[6]) {
    uint64_t h=mac_mix64(seed ^ UINT64_C(0x51423842574c414e));
    for (unsigned i=0;i<6;i++) mac[i]=(uint8_t)(h>>(i*8));
    /* locally administered, unicast address; avoid Qualcomm's generated OUI */
    mac[0]=(uint8_t)((mac[0]&0xfcu)|0x02u);
    if (generated_wmi_mac(mac)) mac[0]^=0x04u;
}

static void receive_management(const uint8_t *frame, unsigned length, unsigned mhz, int rssi) {
    if (length < 36 || (frame[0] & 0x0c) || ((frame[0] >> 4) != 8 && (frame[0] >> 4) != 5)) return;
    unsigned pos = 36, ssid_len = 0;
    const uint8_t *ssid = NULL;
    while (pos < length) {
        if (length - pos < 2 || frame[pos+1] > length - pos - 2) return;
        unsigned len = frame[pos+1];
        if (!frame[pos] && !ssid) { if (len > 32) return; ssid=frame+pos+2; ssid_len=len; }
        pos += 2+len;
    }
    if (!ssid) return;
    unsigned index;
    for (index=0; index<f.ap_count; index++) if (!memcmp(f.ap[index].bssid,frame+16,6)) break;
    if (index==f.ap_count) {
        if (index==64) return;
        f.ap_count++; memcpy(f.ap[index].bssid,frame+16,6);
    }
    f.ap[index].mhz=mhz; f.ap[index].rssi=rssi; f.ap[index].privacy=!!(frame[34]&0x10);
    if (ssid_len) {
        /* Keep the scan cache printable and JSON-safe: the devcmd state/list
         * replies embed these bytes and tinyjson does not escape quotes. */
        for (unsigned i=0;i<ssid_len;i++)
            f.ap[index].ssid[i]=(ssid[i]>=32 && ssid[i]<127 &&
                ssid[i]!='"' && ssid[i]!='\\') ? ssid[i] : '.';
        f.ap[index].ssid[ssid_len]=0;
    }
    struct wcn_bss *b=&f.ap[index];
    b->capability=get16(frame+34); b->beacon_interval=get16(frame+32);
    b->rsn_len=b->rates_len=b->ht=b->vht=b->wmm=0;
    b->he_operation=wcn_wmi_parse_he(frame+36,length-36,&b->he,b->he_op)==1;
    memset(b->ht_op,0,sizeof(b->ht_op));memset(b->vht_op,0,sizeof(b->vht_op));
    for (pos=36;pos<length;pos+=2+frame[pos+1]) {
        unsigned len=frame[pos+1], id=frame[pos];
        if (id==45 && len==26) { memcpy(b->ht_cap,frame+pos+2,26);b->ht=1; }
        if (id==61 && len==22) memcpy(b->ht_op,frame+pos+2,22);
        if (id==191 && len==12) { memcpy(b->vht_cap,frame+pos+2,12);b->vht=1; }
        if (id==192 && len==5) memcpy(b->vht_op,frame+pos+2,5);
        if (id==221 && len==24 && !memcmp(frame+pos+2,"\x00\x50\xf2\x02\x01\x01",6)) {
            unsigned seen=0;
            for (unsigned ac=0;ac<4;ac++) {
                const uint8_t *a=frame+pos+10+4*ac;unsigned n=(a[0]>>5)&3;
                if ((seen&(1u<<n)) || !(a[0]&15) || (a[1]&15)>(a[1]>>4)) break;
                seen|=1u<<n;memcpy(b->wmm_ac+4*n,a,4);
            }
            b->wmm=seen==15;
        }
        if (id==48) { b->rsn_len=len+2; memcpy(b->rsn,frame+pos,len+2); }
        if ((id==1 || id==50) && len<=sizeof(b->rates)-b->rates_len) {
            memcpy(b->rates+b->rates_len,frame+pos+2,len); b->rates_len+=len;
        }
    }
}

void wcn_wmi_receive(const void *packet, unsigned bytes) {
    const uint8_t *p = packet;
    if (bytes < 4) { f.bad++; return; }
    unsigned event = get32(p) & 0xffffff;
    f.events++;
    /* Validate the entire TLV stream before publishing any state. */
    unsigned pos = 4;
    while (pos < bytes) {
        /* One event with a length the parser cannot walk must not condemn the
         * whole control plane: the firmware emits event types we do not model,
         * and taking that as fatal restarted the entire controller (~5s of
         * silence per hit). Skip the event and name it in the log instead. */
        if (bytes - pos < 4 || get16(p+pos) > bytes - pos - 4) {
            f.bad++;
            if (f.bad<=4) wcn_diag("wmi-skip event=%x len=%u pos=%u\n",event,bytes,pos);
            return;
        }
        if (event==0x4009 && get16(p+pos+2)==18) {
            unsigned end=pos+4+get16(p+pos);
            for (unsigned off=pos+4;off<end;) {
                if (end-off<4 || get16(p+off)>end-off-4) { f.bad++;return; }
                off+=4+get16(p+off);
            }
        }
        pos += 4 + get16(p+pos);
    }
    /* Evidence first: the firmware narrates its own state through events we
     * do not model (peer PS state change, beacon loss, channel switch...). Log
     * the shape of every event id seen for the first time, bounded, so a link
     * that dies silently still leaves the firmware's side of the story. */
    {
        static uint16_t known[32];
        static unsigned known_count;
        unsigned seen=0;
        for (unsigned i=0;i<known_count;i++) if (known[i]==event) seen=1;
        if (!seen && known_count<32) {
            known[known_count++]=(uint16_t)event;
            char tags[96]; unsigned used=0; tags[0]=0;
            for (unsigned q=4;q<bytes && used+12<sizeof(tags);) {
                unsigned l2=get16(p+q), t2=get16(p+q+2);
                used+=snprintf(tags+used,sizeof(tags)-used," %x/%u",t2,l2);
                if (l2+4>bytes-q) break;
                q+=4+l2;
            }
            wcn_diag("wmi-event id=%x len=%u tags:%s\n",event,bytes,tags);
        }
    }
    const uint8_t *mgmt = NULL, *frame = NULL;
    const uint8_t *reg = NULL, *rules = NULL;
    unsigned rules_len=0;
    unsigned frame_len=0, mgmt_len=0;
    unsigned ready_seen=0, ready_extra_count=0;
    const uint8_t *ready_extra=NULL;
    unsigned ready_extra_len=0;
    for (pos = 4; pos < bytes;) {
        unsigned len = get16(p+pos), tag = get16(p+pos+2);
        const uint8_t *v = p + pos + 4;
        if (event == 1 && tag == 32 && len >= 76) {
            f.chains = get32(v+36); f.memory_requests = get32(v+72);
            if (!f.chains || f.chains > 2 || f.memory_requests) { f.failed = 1; return; }
            f.service_ready = 1;
        }
        if (f.probe_on && event == 1 && tag == 16 && len >= 4 && len <= 128 && !(len % 4)) {
            f.svc_words = len / 4;
            for (unsigned i = 0; i < f.svc_words; i++) f.svc[i] = get32(v + i*4);
            if (!f.svc_logged) {
                f.svc_logged = 1;
                char line[320]; unsigned used = 0;
                used += snprintf(line+used, sizeof(line)-used, "wmi-svc words=%u", f.svc_words);
                for (unsigned i = 0; i < f.svc_words && used+9 < sizeof(line); i++)
                    used += snprintf(line+used, sizeof(line)-used, " %08x", f.svc[i]);
                wcn_diag("%s\n", line);
            }
        }
        if (event==0x4009 && tag==18) {
            for (unsigned off=0;off<len;) {
                unsigned length=get16(v+off),id=get16(v+off+2);const uint8_t *m=v+off+4;
                /* Capabilities for the selected DBS mode, 5 GHz on LMAC0. */
                if (id==528 && length>=236 && get32(m)==1 && get32(m+4)==1 &&
                    !get32(m+8) && (get32(m+16)&2)) {
                    f.vht5=get32(m+64);f.nss160=0;
                    memset(&f.he5,0,sizeof(f.he5));
                    memcpy(f.he5.mac,m+72,4);memcpy(f.he5.mac+4,m+204,2);
                    memcpy(f.he5.phy,m+100,11);
                    memset(f.he5.mcs,255,sizeof(f.he5.mcs));memcpy(f.he5.mcs,m+76,4);
                    if (f.he5.phy[0]&8) memcpy(f.he5.mcs+4,m+76,4);
                    f.he5.present=get32(m+72) && (f.he5.phy[0]&4) &&
                        (get16(m+76)&3)!=3 && (get16(m+78)&3)!=3;
                    if (f.he5.phy[6]&128) {
                        unsigned last=get32(m+152),ru=get32(m+156),bit=7;
                        if (last>7 || !ru || ru>15) f.he5.present=0;
                        else {
                            f.he5.ppe[0]=last|(ru<<3);
                            for (unsigned ss=0;ss<=last;ss++) for (unsigned r=0;r<4;r++) if (ru&(1u<<r)) {
                                unsigned v=(get32(m+160+ss*4)>>(6*r))&63;
                                v=((v>>3)&7)|((v&7)<<3);
                                for (int j=5;j>=0;j--,bit++) f.he5.ppe[bit/8]|=((v>>j)&1)<<(bit%8);
                            }
                        }
                    }
                    unsigned tx=__builtin_popcount(get32(m+80)),rx=__builtin_popcount(get32(m+84));
                    unsigned nss=tx<rx ? tx:rx,ratio=get32(m+232);
                    if (get32(m+56)==3 && nss && nss<=2 && (ratio&1)) {
                        if (((ratio>>1)&15)==2) f.nss160=nss;
                        else if (!((ratio>>1)&15)) f.nss160=nss/2;
                    }
                }
                off+=4+length;
            }
        }
        if (f.probe_on && event==0x4009 && tag==18) {
            /* WMI_TAG_DMA_RING_CAPABILITIES entries (24-byte structs). The tag
             * number shifted by 4 between ath11k reference revisions; accept
             * both and validate the shape. module 0 = spectral, 1 = CFR. */
            for (unsigned off=0;off+4<=len;) {
                unsigned length=get16(v+off),id=get16(v+off+2);const uint8_t *m=v+off+4;
                if (length+4>len-off) break;
                if (length==20 && f.dbring_seen<8) {
                    f.dbring_seen++;
                    wcn_diag("wmi-dbring-cand tag=%u pdev=%u module=%u elem=%u sz=%u align=%u\n",
                             id,get32(m),get32(m+4),get32(m+8),get32(m+12),get32(m+16));
                }
                if ((id==703 || id==707) && length==20 && f.dbring_count<4) {
                    unsigned pdev=get32(m),module=get32(m+4);
                    if (pdev<=2 && module<=1) {
                        f.dbring[f.dbring_count].pdev=pdev;
                        f.dbring[f.dbring_count].module=module;
                        f.dbring[f.dbring_count].min_elem=get32(m+8);
                        f.dbring[f.dbring_count].min_buf_sz=get32(m+12);
                        f.dbring[f.dbring_count].min_buf_align=get32(m+16);
                        f.dbring_count++;
                        wcn_diag("wmi-dbring pdev=%u module=%u min_elem=%u buf_sz=%u align=%u\n",
                                 pdev,module,get32(m+8),get32(m+12),get32(m+16));
                    }
                }
                off+=4+length;
            }
        }
        if (event == 0x4009 && tag == 428) f.ext_ready = 1;
        if (event == 0x4022 && tag == 820) f.ext2_ready = 1;
        if (event == 2 && tag == 35 && len >= 36) {
            unsigned status=get32(v+32);
            if (status || (v[24]&1)) { f.failed=1; return; }
            memcpy(f.mac,v+24,6);
            /* The fixed READY structure is followed by num_extra_mac_addr
             * at offset 40.  Keep this separate from the primary address so
             * the array can be parsed regardless of TLV order. */
            ready_seen=1;
            ready_extra_count=len>=44 ? get32(v+40):0;
        }
        if (event == 2 && tag == 19 && !ready_extra) {
            /* WMI_TAG_ARRAY_FIXED_STRUCT contains wmi_mac_addr entries,
             * which are 8 bytes (6-byte MAC plus two reserved bytes). */
            ready_extra=v;
            ready_extra_len=len;
        }
        if (event==0x3001 && tag==36 && len>=24 &&
            get32(v+12)==0xa001 && get32(v+16)==(0xa000 | f.scan_id) &&
            !get32(v+20) && (f.scan_active || f.scan_cancelling)) {
            unsigned type=get32(v), reason=get32(v+4);
            f.scan_events++;
            if (type & 1) f.scan_active=1;
            if (type & (2|0x40)) {
                f.scan_active=f.scan_cancelling=0; f.scan_done=1;
                f.scan_reason=f.scan_timedout ? 3 : reason;
            }
        }
        if (event==0x7001 && tag==44 && len>=68) { mgmt=v; mgmt_len=len; }
        if (event==0x7001 && tag==17) { frame=v; frame_len=len; }
        if (event==0x3a001 && tag==609 && len>=56) reg=v;
        if (event==0x3a001 && tag==18) { rules=v; rules_len=len; }
        wcn_sta_event(event,tag,v,len);
        pos += len + 4;
    }
    if (event == 2 && ready_seen) {
        unsigned count=ready_extra_count;
        f.extra_mac_count=count;
        f.extra_mac_valid=0;
        memset(f.extra_mac,0,sizeof(f.extra_mac));
        if (count > 16) count=16;
        if (count && (!ready_extra || ready_extra_len < count*8)) {
            wcn_log("wcn: WMI READY extra MAC array malformed len=%u need=%u\n",
                    ready_extra_len,count*8);
            count=0;
        }
        for (unsigned i=0;i<count;i++) {
            const uint8_t *mac=ready_extra+i*8;
            /* A generated 00:03:7f address is not a module identity.  Keep
             * the first real address available as a WMI module fallback. */
            unsigned any=0;
            for (unsigned j=0;j<6;j++) any|=mac[j];
            if (!f.extra_mac_valid && any && !(mac[0]&1) &&
                !generated_wmi_mac(mac)) {
                memcpy(f.extra_mac,mac,6);
                f.extra_mac_valid=1;
            }
        }
        int mac_override=0;
        if (permanent_mac_valid) {
            memcpy(f.mac,permanent_mac,sizeof(f.mac));
            mac_override=2;
        } else if (generated_wmi_mac(f.mac) && f.extra_mac_valid) {
            memcpy(f.mac,f.extra_mac,sizeof(f.mac));
            mac_override=3;
        } else if (generated_wmi_mac(f.mac)) {
            /* Explicit /etc/wlan.mac provisioning wins over the automatic
             * deterministic derivation.  Identical unprogrammed WCN6855
             * endpoints fold only the PCI identity into the seed, so two
             * boards can derive the same address and
             * collide on one AP: association (management) succeeds, but the
             * AP already holds an authorized 4-way session for that address
             * and does not re-run the handshake, so the supplicant times
             * out (WPA handshake-timeout).  A real module address exposed
             * by the module above still wins over the host file. */
            int override=station_mac(f.mac);
            if (override < 0) { f.failed=1;return; }
            if (override > 0) {
                mac_override=5;
            } else if (hardware_seed_valid) {
                mac_from_hardware_seed(hardware_seed,f.mac);
                mac_override=4;
            }
        }
        f.ready=1;
        f.radio_ms=kernel_tic_ms(0);
        if (country_load()) { f.failed=1;return; }
        if (country[0]) f.country_state=1;
        if (generated_wmi_mac(f.mac))
            wcn_log("wcn: WLAN MAC is a generated fallback; provision /etc/wlan.mac\n");
        /* Persist which address the AP will see: a shared/derived MAC shows
         * up here as override=0/4 and is the first thing to rule out when the
         * 4-way never completes. */
        wcn_diag("wmi-ready mac=%02x:%02x:%02x:%02x:%02x:%02x override=%d seed=%u country=%c%c\n",
                f.mac[0],f.mac[1],f.mac[2],f.mac[3],f.mac[4],f.mac[5],mac_override,
                hardware_seed_valid ? 1u : 0u,country[0]?country[0]:'-',
                country[1]?country[1]:'-');
    }
    if (reg && rules && !get32(reg) && get32(reg+4)<2) {
        unsigned phy=get32(reg+4), count=get32(reg+48)+get32(reg+52);
        if (count<=32 && count==rules_len/16 && !(rules_len%16)) {
            unsigned valid=1;
            for (unsigned i=0;i<count;i++)
                if (get16(rules+i*16)!=12 || get16(rules+i*16+2)!=608) valid=0;
            if (valid) {
                f.reg[phy].count=count; f.reg[phy].valid=1;f.reg[phy].max_bw5=get32(reg+44);
                if (f.country_state==2 && reg[8]==(uint8_t)country[0] && reg[9]==(uint8_t)country[1]) f.country_seen|=1u<<phy;
                for (unsigned i=0;i<count;i++) {
                    const uint8_t *v=rules+i*16+4;
                    f.reg[phy].rule[i].start=get16(v);
                    f.reg[phy].rule[i].end=get16(v+2);
                    f.reg[phy].rule[i].power=v[6];
                    f.reg[phy].rule[i].bw=get16(v+4);
                    f.reg[phy].rule[i].flags=get16(v+8);
                }
            }
        }
    }
    if (mgmt && frame && mgmt_len>=68 && !get32(mgmt+20) && get32(mgmt+16)<=frame_len) {
        f.management_rx++;
        wcn_sta_management(frame,get32(mgmt+16),get32(mgmt+64));
        receive_management(frame,get32(mgmt+16),get32(mgmt+64),(int32_t)get32(mgmt+44));
    }
}

static int send_channel_list(void) {
    struct {
        uint32_t command;
        struct wmi_scan_chan_list_cmd cmd;
        uint32_t array;
        struct wmi_channel ch[SCAN_CHANNELS];
    } p;
    memset(&p,0,sizeof(p)); p.command=0x3003;
    p.cmd.tlv_header=tlv(79,sizeof(p.cmd)-4); p.cmd.num_scan_chans=SCAN_CHANNELS;
    p.array=tlv(18,sizeof(p.ch));
    for (unsigned i=0;i<SCAN_CHANNELS;i++) {
        p.ch[i].tlv_header=tlv(80,sizeof(p.ch[i])-4);
        p.ch[i].mhz=p.ch[i].band_center_freq1=scan_freqs[i];
        /* Passive reception only; leave all transmit power limits at zero. */
        p.ch[i].info=0x80 | (scan_freqs[i]<3000 ? 1 : 0);
    }
    return wcn_htc_wmi_send(&p,sizeof(p));
}

static int send_vdev(void) {
    struct {
        uint32_t command;
        struct wmi_vdev_create_cmd cmd;
        uint32_t array;
        struct wmi_vdev_txrx_streams streams[2];
    } p;
    memset(&p,0,sizeof(p)); p.command=0x5001;
    p.cmd.tlv_header=tlv(86,sizeof(p.cmd)-4); p.cmd.vdev_type=2;
    memcpy(p.cmd.vdev_macaddr.addr,f.mac,6); p.cmd.num_cfg_txrx_streams=2;
    p.array=tlv(18,sizeof(p.streams));
    for (unsigned i=0;i<2;i++) {
        p.streams[i].tlv_header=tlv(411,sizeof(p.streams[i])-4);
        p.streams[i].band=i; /* WMI chainmask bands: 2 GHz = 0, 5 GHz = 1. */
        p.streams[i].supported_tx_streams=p.streams[i].supported_rx_streams=f.chains;
    }
    return wcn_htc_wmi_send(&p,sizeof(p));
}

static int send_scan(void) {
    struct {
        uint32_t command;
        struct wmi_start_scan_cmd cmd;
        uint32_t array, channels[SCAN_CHANNELS], ssids, bssids, ies;
    } p;
    memset(&p,0,sizeof(p)); p.command=0x3001;
    p.cmd.tlv_header=tlv(77,sizeof(p.cmd)-4);
    p.cmd.scan_id=0xa000|f.scan_id; p.cmd.scan_req_id=0xa001;
    p.cmd.scan_priority=2; p.cmd.notify_scan_events=0x1ff;
    p.cmd.dwell_time_active=40; p.cmd.dwell_time_passive=120;
    p.cmd.dwell_time_active_2g=40; p.cmd.dwell_time_passive_6g=120;
    p.cmd.min_rest_time=50; p.cmd.max_rest_time=500;
    p.cmd.idle_time=50; p.cmd.max_scan_time=20000; p.cmd.probe_delay=5;
    p.cmd.scan_ctrl_flags=1 | 0x100 | 0x10000;
    p.cmd.num_chan=SCAN_CHANNELS;
    p.array=tlv(16,sizeof(p.channels));
    for (unsigned i=0;i<SCAN_CHANNELS;i++) p.channels[i]=scan_freqs[i];
    p.ssids=p.bssids=tlv(19,0); p.ies=tlv(17,0);
    if (wcn_htc_wmi_send(&p,sizeof(p))) return -1;
    return 0;
}

static int send_scan_cancel(void) {
    struct {
        uint32_t command, header, requestor, scan_id, type, vdev, pdev;
    } p = {0x3002, 0, 0xa001, 0xa000 | f.scan_id, 0, 0, 0};
    p.header=tlv(78,sizeof(p)-8);
    return wcn_htc_wmi_send(&p,sizeof(p));
}

static int send_init(void) {
    struct {
        uint32_t command, header, abi[6], chunks;
        struct wmi_resource_config resource;
        uint32_t memory_array;
    } p;
    memset(&p, 0, sizeof(p));
    p.command = 1; p.header = tlv(74, 28); p.memory_array = tlv(18, 0);
    struct wmi_resource_config *r = &p.resource;
    r->tlv_header = tlv(75, sizeof(*r)-4);
    r->num_vdevs=3; r->num_peers=16; r->num_tids=32;
    r->num_offload_peers=3; r->num_offload_reorder_buffs=3;
    r->num_peer_keys=2; r->ast_skid_limit=16;
    r->tx_chain_mask = r->rx_chain_mask = (1u << f.chains)-1;
    r->rx_timeout_pri[0]=r->rx_timeout_pri[1]=r->rx_timeout_pri[2]=100;
    r->rx_timeout_pri[3]=40;
    /* Keep the target-wide default in Native Wi-Fi mode.  The station vdev
     * selects Ethernet-II explicitly after it is created. */
    r->rx_decap_mode=1;
    r->scan_max_pending_req=4; r->bmiss_offload_max_vdev=3;
    r->roam_offload_max_vdev=3; r->roam_offload_max_ap_profiles=8;
    r->tx_dbg_log_size=1024; r->gtk_offload_max_vdev=2;
    r->num_msdu_desc=1024; r->max_frag_entries=10;
    r->num_tdls_vdevs=1; r->num_tdls_conn_table_entries=8;
    r->beacon_tx_offload_max_vdev=2; r->num_multicast_filter_entries=32;
    r->num_wow_filters=22; r->use_pdev_id=1; r->flag1=1u << 5;
    r->flags2=1u << 9;
    if (wcn_htc_wmi_send(&p, sizeof(p))) return -1;
    return 0;
}

void wcn_wmi_poll(void) {
    if (f.failed) return;
    if (f.service_ready && f.ext_ready && f.ext2_ready && !f.init_sent) {
        if (wcn_dp_init()) { f.failed=1; return; }
        if (send_init()) return;
        f.init_sent=1; f.deadline=kernel_tic_ms(0)+20000;
    }
    if (f.init_sent && !f.ready && kernel_tic_ms(0)>=f.deadline) {
        f.failed=1; wcn_log("wcn: WMI READY timeout\n");
    }
    if (!f.ready) return;
    if (!f.hw_mode_sent) {
        /* Set DBS before HTT installs RXDMA rings. Changing mode afterwards
         * can discard the firmware's physical-MAC ring configuration. */
        const uint32_t p[]={0x401e,(515u<<16)|12,0,1,0};
        if (!wcn_htc_wmi_send(p,sizeof(p))) {
            f.hw_mode_sent=1;
            f.radio_ms=kernel_tic_ms(0);
            wcn_diag("hw-mode sent\n");
        }
        return;
    }
    if (!f.idle_ps_sent) {
        /* The radio must never park on its own: sleep is a command-only
         * state (powerd's wl0 sleep/wake toggles the STA PS mode). The
         * firmware's default idle power save still parks the radio after a
         * few idle seconds even with STA PS mode=0, and the AP then drops
         * the station (AP-disconnected/rx-dead after idle gaps). Explicitly
         * disable it with WMI_PDEV_PARAM_IDLE_PS_CONFIG=0 (pdev set-param
         * cmd 0x4003, TLV tag 82, param 0x2c) on both DBS pdevs. Never send
         * =1 (ath11k's idle_ps=true path): on this firmware it drives a deep
         * coordinated park that strands in-flight TX completions for 30-58s
         * and forces link restarts even with the wake policy set. A send
         * lost to WMI credit exhaustion is retried on the next poll; the
         * idle keepalive in wcn_sta_poll stays as a second guard. WCN6855
         * is single_pdev_only: both bands share host pdev 0. */
        const uint32_t p[]={0x4003,(82u<<16)|12,0,0x2c,0};
        if (!wcn_htc_wmi_send(p,sizeof(p))) {
            f.idle_ps_sent=1;
            wcn_diag("idle-ps disabled pdev=0\n");
        }
        return;
    }
    if (f.country_state==1) {
        f.country_seen=f.country_sent=0;f.country_mask=(f.reg[0].valid ? 1:0)|(f.reg[1].valid ? 2:0);
        if (!f.country_mask) f.country_mask=3;
        f.reg[0].valid=f.reg[1].valid=0;f.channels_sent=0;
        f.country_state=2;f.country_deadline=kernel_tic_ms(0)+8000;
        return;
    }
    if (f.country_state==2) {
        /* The firmware updates only the addressed pdev, even in DBS mode. */
        for (unsigned phy=0;phy<2;phy++) if ((f.country_mask & (1u<<phy)) && !(f.country_sent & (1u<<phy))) {
            uint32_t p[]={0x3a001,(607u<<16)|8,phy+1,(uint8_t)country[0]|((uint32_t)(uint8_t)country[1]<<8)};
            if (!wcn_htc_wmi_send(p,sizeof(p))) f.country_sent|=1u<<phy;
            break;
        }
        if ((f.country_seen&f.country_mask)==f.country_mask) {
            f.country_state=0;
            f.radio_ms=kernel_tic_ms(0);
            wcn_diag("country applied=%s mask=%u\n",country,f.country_mask);
        }
        else { if (kernel_tic_ms(0)>=f.country_deadline) { f.failed=1;wcn_log("wcn: country update timeout\n"); } return; }
    }
    if (f.scan_pending) {
        if (kernel_tic_ms(0)>=f.scan_deadline) {
            f.scan_pending=0; f.scan_done=1; f.scan_reason=3;
            return;
        }
        if (!f.channels_sent) { if (!send_channel_list()) f.channels_sent=1; }
        else if (!f.vdev_sent) { if (!send_vdev()) f.vdev_sent=1; }
        else if (!send_scan()) {
            f.scan_pending=0; f.scan_active=1; f.scan_deadline=kernel_tic_ms(0)+25000;
        }
    }
    if (f.scan_active && !f.scan_cancelling && kernel_tic_ms(0)>=f.scan_deadline) {
        f.scan_cancelling=1; f.scan_timedout=1;
        f.scan_deadline=kernel_tic_ms(0)+3000;
        wcn_log("wcn: passive scan timeout; requesting cancellation\n");
    }
    if (f.scan_cancelling) {
        if (f.scan_cancelling==1 && !send_scan_cancel()) f.scan_cancelling=2;
        if (kernel_tic_ms(0)>=f.scan_deadline) {
            /* Do not reuse a vdev while firmware may still be scanning. */
            f.failed=1;
            wcn_log("wcn: scan cancellation timeout; stop/start required\n");
        }
    }
}
void wcn_wmi_reset(void) {
    memset(&f,0,sizeof(f));
    FILE *fp=fopen("/etc/wlan.spectral-probe","r"); if(fp){fclose(fp);f.probe_on=1;}
    fp=fopen("/etc/wlan.scan-assoc","r"); if(fp){fclose(fp);f.scan_assoc=1;}
}
int wcn_wmi_station_available(void) {
    return wcn_wmi_ready() && !f.country_state && f.vdev_sent && !f.scan_pending && !f.scan_active && !f.scan_cancelling;
}
void wcn_wmi_status(char *out, size_t size) {
    snprintf(out,size,"wmi_ready=%u wmi_events=%u wmi_bad=%u wmi_failed=%u scan_active=%u aps=%u extra_macs=%u extra_valid=%u",
             f.ready,f.events,f.bad,f.failed,f.scan_active,f.ap_count,
             f.extra_mac_count,f.extra_mac_valid);
}
static unsigned svc_bit(unsigned bit) {
    return bit/32 < f.svc_words ? (f.svc[bit/32] >> (bit%32)) & 1 : 0;
}
/* Spectral (hardware FFT) capability evidence, gathered passively from the
 * firmware's own SERVICE_READY / SERVICE_READY_EXT announcements. The ath11k
 * spectral path needs WMI_TLV_SERVICE_FREQINFO_IN_METADATA (219) plus a
 * direct-buffer ring cap for module 0 (spectral); WMI_TLV_SERVICE_AUX_SPECTRAL_INTF
 * (86) is reported as extra evidence. */
void wcn_wmi_spectral_cap(char *out, size_t size) {
    unsigned spectral_ring = 0;
    for (unsigned i = 0; i < f.dbring_count; i++)
        if (f.dbring[i].module == 0) spectral_ring = 1;
    size_t pos = snprintf(out, size,
        "svc_words=%u aux_spectral_intf(86)=%u freqinfo_in_metadata(219)=%u dbring_caps=%u spectral_ring=%u\n",
        f.svc_words, svc_bit(86), svc_bit(219), f.dbring_count, spectral_ring);
    if (pos >= size) return;
    pos += snprintf(out+pos, size-pos, "svc:");
    for (unsigned i = 0; i < f.svc_words && pos+9 < size; i++)
        pos += snprintf(out+pos, size-pos, " %08x", f.svc[i]);
    if (pos+1 >= size) return;
    pos += snprintf(out+pos, size-pos, "\n");
    for (unsigned i = 0; i < f.dbring_count && pos+64 < size; i++)
        pos += snprintf(out+pos, size-pos,
            "dbring[%u] pdev=%u module=%u min_elem=%u buf_sz=%u align=%u\n",
            i, f.dbring[i].pdev, f.dbring[i].module, f.dbring[i].min_elem,
            f.dbring[i].min_buf_sz, f.dbring[i].min_buf_align);
    if (pos+32 >= size) return;
    snprintf(out+pos, size-pos, "hw_spectral=%s\n",
        (svc_bit(219) && spectral_ring) ? "possible" : "absent");
}
int wcn_wmi_ready(void) { return f.ready && f.hw_mode_sent && !f.failed; }
unsigned wcn_wmi_events(void) { return f.events; }
unsigned wcn_wmi_management(void) { return f.management_rx; }
int wcn_wmi_radio_settled(void) {
    /* The delay is opt-in (/etc/wlan.settle holds a millisecond value). The
     * historical bring-up that did receive frames installed the rings
     * immediately after WMI READY, so the gate must be off unless asked for. */
    FILE *fp=fopen("/etc/wlan.settle","r");
    if (!fp) return 1;
    fclose(fp);
    if (!(f.ready && f.hw_mode_sent && !f.failed && !f.country_state)) return 0;
    /* The firmware keeps initialising its own RXDMA/REO blocks for a while
     * after WMI READY. Rings installed inside that window are acknowledged
     * (rings=22/22, rc=0) and never armed: the RX buffer ring is never
     * consumed again for the rest of the boot, so no frame ever reaches the
     * host and every handshake ends in handshake-timeout. Measured: the whole
     * install sequence went out 41 ms after READY in the failing boots, and
     * only a bring-up that ran later ever received. Let the radio go quiet. */
    if (f.radio_ms && kernel_tic_ms(0) < f.radio_ms + WCN_RADIO_SETTLE_MS) return 0;
    return 1;
}
void wcn_wmi_mac(uint8_t mac[6]) { memcpy(mac,f.mac,6); }
/* Band preference for BSS selection: "2g"/"2.4" keeps the join on 2.4 GHz,
 * "5g"/"5" on 5 GHz, anything else (or no file) uses the RSSI rules below.
 * Purely a selection knob, so the split can be A/B'd without a rebuild. */
static int band_pref(void) {
    FILE *fp=fopen("/etc/wlan.band","r");
    char v[8]={0};unsigned n;
    if (!fp) return 0;
    n=fread(v,1,7,fp);fclose(fp);
    if (n && v[0]=='2') return 1;
    if (n && v[0]=='5') return 2;
    return 0;
}

/* A 5 GHz BSS this weak cannot hold the wide HE link the join asks for: auth and
 * assoc still get through at low MCS, so the association "succeeds", while the
 * EAPOL/data frames fail FCS and never reach host memory - measured as
 * rxfill=0 with wpa failed=handshake-timeout on a BSS that scans at -75 dBm
 * while its 2.4 GHz sibling is at -7 dBm. Skipping these is what keeps the
 * station on the band that actually delivers frames. */
#define WCN_WEAK_5G_DBM (-68)

int wcn_wmi_find_bss(const char *ssid,struct wcn_bss *bss) {
    int found=-1,best=-1000,logged=0;
    int band=band_pref();
    for (unsigned i=0;i<f.ap_count;i++) {
        const struct wcn_bss *b=&f.ap[i];
        int power;
        if (strcmp(ssid,b->ssid)) continue;
        power=wcn_wmi_channel_power(b->mhz);
        /* Every candidate goes into the persistent log: which BSS was visible,
         * at what level, and whether this driver could use it. */
        if (!logged)
            wcn_diag("scan-bss ssid=%s bssid=%02x:%02x:%02x:%02x:%02x:%02x mhz=%u rssi=%d "
                     "ht=%u vht=%u wmm=%u privacy=%u power=%d weak5g=%u\n",
                     b->ssid,b->bssid[0],b->bssid[1],b->bssid[2],b->bssid[3],b->bssid[4],
                     b->bssid[5],b->mhz,b->rssi,b->ht,b->vht,b->wmm,b->privacy,power,
                     (unsigned)(b->mhz>3000 && b->rssi<WCN_WEAK_5G_DBM));
        if (band==1 && b->mhz>3000) continue;
        if (band==2 && b->mhz<3000) continue;
        if (power<0) continue;
        if (b->mhz>3000 && b->rssi<WCN_WEAK_5G_DBM) continue;
        /* Strong VHT has more capacity even beside a much louder 2.4 GHz
         * BSS. Reduce the bias near the 5 GHz coverage edge. */
        int bias=b->mhz>3000 && b->ht && b->vht && b->wmm && b->rssi>=-72 ?
            (b->rssi>=-65 ? 40:25):0;
        int score=b->rssi+bias;
        if (found<0 || score>best) { found=i;best=score; }
    }
    if (found<0) return -1;
    logged=1;
    *bss=f.ap[found];
    wcn_diag("bss-pick bssid=%02x:%02x:%02x:%02x:%02x:%02x mhz=%u rssi=%d band=%d\n",
             bss->bssid[0],bss->bssid[1],bss->bssid[2],bss->bssid[3],bss->bssid[4],
             bss->bssid[5],bss->mhz,bss->rssi,band);
    return 0;
}
unsigned wcn_wmi_chains(void) { return f.chains; }
unsigned wcn_wmi_vht_caps(void) { return f.vht5; }
unsigned wcn_wmi_nss160(void) { return f.nss160; }
const struct wcn_he_caps *wcn_wmi_he_caps(void) { return &f.he5; }
/* Standard and revised VHT Operation encodings for contiguous 160 MHz.
 * 80+80 and extended-NSS-only capability encodings remain unsupported. */
unsigned wcn_wmi_bss_160_center(const struct wcn_bss *b) {
    unsigned cap=(get32(b->vht_cap)>>2)&3,channel=0;
    if (!b->vht || b->mhz<5000 || (cap!=1 && cap!=2)) return 0;
    if (b->vht_op[0]==2 && !b->vht_op[2]) channel=b->vht_op[1];
    if (b->vht_op[0]==1 && b->vht_op[2] &&
        (b->vht_op[1]+8u==b->vht_op[2] || b->vht_op[2]+8u==b->vht_op[1])) {
        unsigned primary80=5000+5*b->vht_op[1];
        unsigned delta=b->mhz>primary80 ? b->mhz-primary80:primary80-b->mhz;
        if (delta==10 || delta==30) channel=b->vht_op[2];
    }
    if (channel!=50 && channel!=114 && channel!=163) return 0;
    unsigned center=5000+5*channel,delta=b->mhz>center ? b->mhz-center:center-b->mhz;
    return delta<=70 && delta%20==10 ? center:0;
}
int wcn_wmi_station_width_power(const struct wcn_bss *b,unsigned center,unsigned width) {
    if (width!=160) return wcn_wmi_channel_width_power(b->mhz,center,width);
    /* Only follow a discovered AP's complete 160 MHz channel. The primary
     * must permit active station traffic. DFS on secondary subchannels is
     * managed by the AP; this does not enable active scanning or AP mode. */
    if (center!=wcn_wmi_bss_160_center(b) || wcn_wmi_channel_power(b->mhz)<0) return -1;
    int power=-1;unsigned phys=0;
    for (unsigned phy=0;phy<2;phy++) {
        if (!f.reg[phy].valid) continue;
        if (f.reg[phy].max_bw5<160) return -1;
        phys++;
        /* Adjacent 5 GHz rules use AUTO_BW in Linux ath11k/reg.c. Check
         * complete coverage and the lowest power across all subchannels. */
        for (unsigned mhz=center-70;mhz<=center+70;mhz+=20) {
            unsigned covered=0;
            for (unsigned i=0;i<f.reg[phy].count;i++) {
                if (mhz-10<f.reg[phy].rule[i].start || mhz+10>f.reg[phy].rule[i].end) continue;
                unsigned flags=f.reg[phy].rule[i].flags;
                if (flags&(1|2|16|64|128|256|2048) || f.reg[phy].rule[i].bw<80) return -1;
                unsigned limit=f.reg[phy].rule[i].power;
                if (power<0 || limit<(unsigned)power) power=limit;
                covered=1;
            }
            if (!covered) return -1;
        }
    }
    return phys ? power:-1;
}
int wcn_wmi_scan_finished(void) { return f.scan_done && !f.scan_pending && !f.scan_active && !f.scan_cancelling; }
int wcn_wmi_scanning(void) { return f.scan_pending || f.scan_active || f.scan_cancelling; }
int wcn_wmi_failed(void) { return f.failed; }
unsigned wcn_wmi_scan_count(void) { return f.ap_count; }
const struct wcn_bss *wcn_wmi_scan_bss(unsigned index) {
    return index < f.ap_count ? &f.ap[index] : NULL;
}

/* Decode the RSNE stored by receive_management() into the same short labels
 * the pi5 driver publishes ("wpa2-psk"/"ccmp"/...), so the desktop wifi app
 * renders both platforms identically. Only RSN (WPA2/WPA3) is examined: the
 * firmware management frames retain no WPA1 vendor IE copy. */
static void note_cipher(const uint8_t *s, int *ccmp, int *tkip, int *wep) {
    if (s[0] != 0x00 || s[1] != 0x0f || s[2] != 0xac) return;
    unsigned type = s[3];
    if (type == 4) *ccmp = 1;
    else if (type == 2) *tkip = 1;
    else if (type == 1 || type == 5) *wep = 1;
}

static void note_akm(const uint8_t *s, int *psk, int *eap, int *sae, int *owe) {
    if (s[0] != 0x00 || s[1] != 0x0f || s[2] != 0xac) return;
    unsigned type = s[3];
    if (type == 2 || type == 6) *psk = 1;
    else if (type == 1 || type == 3) *eap = 1;
    else if (type == 8 || type == 9) *sae = 1;
    else if (type == 18) *owe = 1;
}

void wcn_wmi_describe(const struct wcn_bss *b, char *auth, size_t auth_len,
                      char *cipher, size_t cipher_len) {
    int ccmp = 0, tkip = 0, wep = 0, psk = 0, eap = 0, sae = 0, owe = 0;
    int rsn = 0;

    if (auth == NULL || auth_len == 0 || cipher == NULL || cipher_len == 0)
        return;
    auth[0] = cipher[0] = 0;
    if (b == NULL) {
        snprintf(auth, auth_len, "unknown");
        snprintf(cipher, cipher_len, "unknown");
        return;
    }

    if (b->rsn_len >= 10 && b->rsn[0] == 48 && b->rsn[1] + 2u <= b->rsn_len) {
        const uint8_t *p = b->rsn + 2;
        unsigned left = b->rsn[1];
        /* version, then the group cipher suite */
        if (left >= 6 && get16(p) == 1) {
            rsn = 1;
            note_cipher(p + 2, &ccmp, &tkip, &wep);
            p += 6;
            left -= 6;
            /* pairwise cipher suite list, then the AKM suite list */
            if (left >= 2) {
                unsigned cnt = get16(p);
                p += 2;
                left -= 2;
                for (unsigned i = 0; i < cnt && left >= 4; i++, p += 4, left -= 4)
                    note_cipher(p, &ccmp, &tkip, &wep);
                if (left >= 2) {
                    cnt = get16(p);
                    p += 2;
                    left -= 2;
                    for (unsigned i = 0; i < cnt && left >= 4; i++, p += 4, left -= 4)
                        note_akm(p, &psk, &eap, &sae, &owe);
                }
            }
        }
    }

    if (!b->privacy && !rsn)
        snprintf(auth, auth_len, "open");
    else if (sae || owe) {
        if (sae)
            snprintf(auth, auth_len, "wpa3-sae");
        else
            snprintf(auth, auth_len, "wpa3-owe");
    } else if (rsn) {
        if (psk && eap)
            snprintf(auth, auth_len, "wpa2-psk/eap");
        else if (psk)
            snprintf(auth, auth_len, "wpa2-psk");
        else if (eap)
            snprintf(auth, auth_len, "wpa2-eap");
        else
            snprintf(auth, auth_len, "wpa2");
    } else
        snprintf(auth, auth_len, "wep");

    if (ccmp && tkip)
        snprintf(cipher, cipher_len, "ccmp/tkip");
    else if (ccmp)
        snprintf(cipher, cipher_len, "ccmp");
    else if (tkip)
        snprintf(cipher, cipher_len, "tkip");
    else if (wep || (b->privacy && !rsn))
        snprintf(cipher, cipher_len, "wep");
    else if (!b->privacy)
        snprintf(cipher, cipher_len, "none");
    else
        snprintf(cipher, cipher_len, "unknown");
}

const char *wcn_wmi_net_type(const struct wcn_bss *b) {
    if (b == NULL) return "unknown";
    if (b->capability & 0x0010) return "infra";
    if (b->capability & 0x0002) return "adhoc";
    return "unknown";
}
int wcn_wmi_channel_power(unsigned mhz) { return wcn_wmi_channel_width_power(mhz,mhz,20); }
int wcn_wmi_channel_width_power(unsigned mhz,unsigned center,unsigned width) {
    if ((width!=20 && width!=40 && width!=80) || center<width/2 || mhz+10>center+width/2 || mhz< center-width/2+10) return -1;
    int power=-1;
    for (unsigned phy=0;phy<2;phy++) {
        if (!f.reg[phy].valid) continue;
        for (unsigned i=0;i<f.reg[phy].count;i++) {
            if (center-width/2<f.reg[phy].rule[i].start || center+width/2>f.reg[phy].rule[i].end || width>f.reg[phy].rule[i].bw) continue;
            /* No active transmission on disabled/no-IR/radar/no-20MHz rules. */
            if (f.reg[phy].rule[i].flags & (1|2|8|64|2048|(width>=40 ? 16:0)|(width>=80 ? 128:0))) return -1;
            unsigned limit=f.reg[phy].rule[i].power;
            if (power<0 || limit<(unsigned)power) power=limit;
        }
    }
    return power>30 ? 30 : power;
}
int wcn_wmi_scan(void) {
    /* ASSOCIATED scans are opt-in via /etc/wlan.scan-assoc (default off =
     * upstream behavior). The firmware scans off-channel while the link
     * stays up (Linux ath11k/NM does connected scans on this same chip). */
    if (f.country_state || (wcn_sta_busy() && !(f.scan_assoc && wcn_sta_associated())) || !wcn_wmi_ready() || f.scan_pending || f.scan_active || f.scan_cancelling) return -1;
    memset(f.ap,0,sizeof(f.ap)); f.ap_count=f.scan_done=f.scan_reason=f.scan_events=0;
    f.scan_id=(f.scan_id+1)&0xfff; if (!f.scan_id) f.scan_id=1;
    f.scan_pending=1; f.scan_timedout=0;
    f.scan_deadline=kernel_tic_ms(0)+5000;
    return 0;
}
int wcn_wmi_scan_cancel(void) {
    if (!wcn_wmi_ready()) return -1;
    if (f.scan_pending) {
        f.scan_pending=0; f.scan_done=1; f.scan_reason=1;
    } else if (f.scan_active && !f.scan_cancelling) {
        f.scan_cancelling=1; f.scan_deadline=kernel_tic_ms(0)+3000;
    } else return -1;
    return 0;
}
void wcn_wmi_scan_results(char *out, size_t size) {
    int n=snprintf(out,size,"scan pending=%u active=%u cancelling=%u done=%u reason=%u events=%u management_rx=%u aps=%u\n",
                   f.scan_pending,f.scan_active,f.scan_cancelling,f.scan_done,f.scan_reason,f.scan_events,f.management_rx,f.ap_count);
    if (n<0 || (size_t)n>=size) return;
    unsigned pos=n;
    for (unsigned i=0;i<f.ap_count && pos<size;i++) {
        n=snprintf(out+pos,size-pos,"%02x:%02x:%02x:%02x:%02x:%02x %u MHz %d dBm %s %s HT=%u VHT=%u HE=%u WMM=%u cap=%08x op=%u/%u/%u\n",
                   f.ap[i].bssid[0],f.ap[i].bssid[1],f.ap[i].bssid[2],f.ap[i].bssid[3],f.ap[i].bssid[4],f.ap[i].bssid[5],
                   f.ap[i].mhz,f.ap[i].rssi,f.ap[i].privacy?"protected":"open",f.ap[i].ssid,f.ap[i].ht,f.ap[i].vht,f.ap[i].he.present && f.ap[i].he_operation,f.ap[i].wmm,get32(f.ap[i].vht_cap),f.ap[i].vht_op[0],f.ap[i].vht_op[1],f.ap[i].vht_op[2]);
        if (n<0 || (size_t)n>=size-pos) return;
        pos+=n;
    }
}
