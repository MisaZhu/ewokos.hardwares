#include <bsp/bsp_eth.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void make_frame(uint8_t *frame, int len, uint32_t seq,
        const uint8_t mac[6]) {
    memset(frame, 0, (size_t)len);
    memcpy(frame, mac, 6);
    frame[6] = 0x02;
    frame[11] = 0x99;
    frame[12] = 0x88;
    frame[13] = 0xb5;
    for(int i = 14; i < len; i++)
        frame[i] = (uint8_t)((uint32_t)i * 13u + seq * 7u);
}

static int recv_match(const uint8_t *frame, int len, const uint8_t mac[6],
        uint32_t seq) {
    uint8_t tmp[2048];
    int n = aqc113_read(tmp, sizeof(tmp));
    if(n != len)
        return -1;
    uint8_t expect[1500];
    if(len > (int)sizeof(expect))
        return -1;
    make_frame(expect, len, seq, mac);
    return memcmp(tmp, expect, (size_t)len) == 0 ? 0 : -1;
}

static int wait_rx(void) {
    for(int i = 0; i < 2000; i++) {
        aqc113_poll();
        if(aqc113_pending_rx())
            return 0;
        usleep(1000);
    }
    return -1;
}

static int loop_test(const uint8_t mac[6]) {
    if(aqc113_set_loopback(0) != 0)
        return -1;
    uint8_t frame[1500];
    int ok = 1;
    static const int sizes[] = {64, 256, 1024, 1500};
    for(uint32_t s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
        int len = sizes[s];
        make_frame(frame, len, s + 1, mac);
        int sent = aqc113_write(frame, (uint32_t)len);
        int rc = (sent == len && wait_rx() == 0 &&
                recv_match(frame, len, mac, s + 1) == 0) ? 0 : -1;
        printf("ethinfo: loop size=%d sent=%d ok=%d\n", len, sent, rc == 0);
        if(rc != 0)
            ok = 0;
    }
    int burst_ok = 0;
    for(uint32_t seq = 1; seq <= 80; seq++) {
        int len = (seq % 2) ? 64 : 512;
        make_frame(frame, len, seq, mac);
        if(aqc113_can_write() == 0 || aqc113_write(frame, (uint32_t)len) != len) {
            printf("ethinfo: loop burst stalled at seq=%u can_write=%d\n",
                    (unsigned)seq, aqc113_can_write());
            ok = 0;
            break;
        }
        if(wait_rx() != 0 || recv_match(frame, len, mac, seq) != 0) {
            printf("ethinfo: loop burst mismatch at seq=%u\n", (unsigned)seq);
            ok = 0;
            break;
        }
        burst_ok++;
    }
    printf("ethinfo: loop burst=%d/80 ok=%d\n", burst_ok, burst_ok == 80);
    aqc113_set_loopback(-1);
    return (ok && burst_ok == 80) ? 0 : -1;
}

int main(void) {
    int rc = aqc113_init();
    printf("ethinfo: aqc113_init rc=%d\n", rc);
    if(rc != 0)
        return 0;
    uint8_t mac[6] = {0};
    int mr = aqc113_read_mac(mac);
    printf("ethinfo: mac rc=%d %02x:%02x:%02x:%02x:%02x:%02x\n",
            mr, (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
            (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    printf("ethinfo: pre can_write=%d pending=%d\n",
            aqc113_can_write(), aqc113_pending_rx());
    aqc113_poll();
    printf("ethinfo: post can_write=%d pending=%d\n",
            aqc113_can_write(), aqc113_pending_rx());
    loop_test(mac);
    return 0;
}
