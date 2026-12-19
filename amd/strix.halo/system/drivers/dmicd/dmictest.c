/* Capture-only client for /dev/dmic0 (ACP PDM DMIC) using the PCM protocol. */
#include <ewoksys/vdevice.h>
#include <ewoksys/proto.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>

struct pcm_config {
    int bit_depth, rate, channels, period_size, period_count;
    int start_threshold, stop_threshold;
};
static const char *g_path = "/dev/dmic0";
static int dc(int cmd, proto_t *in, proto_t *out) {
    PF->init(in);
    PF->init(out);
    return dev_cntl(g_path, cmd, in, out);
}
static int isqrt64(long long v) {
    unsigned long long x = (unsigned long long)v;
    unsigned long long r = 0, bit = 1ull << 62;
    while(bit > x) bit >>= 2;
    while(bit) {
        if(x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; }
        else r >>= 1;
        bit >>= 2;
    }
    return (int)r;
}
static void analyze(const char *tag, const int16_t *s, int samples) {
    long long sum = 0, sum2 = 0;
    int min = 32767, max = -32768, nz = 0, zc = 0, uniq = 0;
    int16_t prev = samples > 0 ? s[0] : 0;
    int16_t seen[16] = {0};
    for(int i = 0; i < samples; i++) {
        int16_t v = s[i];
        sum += v; sum2 += (long long)v * v;
        if(v < min) min = v; if(v > max) max = v;
        if(v != 0) nz++;
        if(i > 0 && ((prev < 0 && v >= 0) || (prev >= 0 && v < 0))) zc++;
        prev = v;
        int dup = 0;
        for(int k = 0; k < uniq && k < 16; k++) if(seen[k] == v) dup = 1;
        if(!dup && uniq < 16) seen[uniq++] = v;
    }
    int mean = samples > 0 ? (int)(sum / samples) : 0;
    int rms = samples > 0 ? isqrt64(sum2 / samples) : 0;
    int hz = samples > 0 ? (zc * 48000) / (2 * samples) : 0;
    printf("dmictest: %s samples=%d min=%d max=%d mean=%d rms=%d "
           "nz=%d zc=%d hz=%d uniq<=16=%d\n",
            tag, samples, min, max, mean, rms, nz, zc, hz, uniq);
}
int main(int argc, char **argv) {
    if(argc > 1) g_path = argv[1];
    int fd = open(g_path, O_RDONLY);
    printf("dmictest: dev=%s open fd=%d\n", g_path, fd);
    if(fd < 0) return 1;
    struct pcm_config cfg = {16, 48000, 2, 2048, 4, 0, 0};
    proto_t in, out;
    PF->init(&in);
    PF->init(&out);
    PF->add(&in, &cfg, sizeof(cfg));
    int r = dev_cntl(g_path, 0xF0, &in, &out);
    printf("dmictest: hw r=%d rc=%d\n", r, proto_read_int(&out));
    r = dc(0xF4, &in, &out);
    printf("dmictest: cap-start r=%d rc=%d\n", r, proto_read_int(&out));
    usleep(150000);
    r = dc(0xF6, &in, &out);
    int running = proto_read_int(&out);
    int lpib = proto_read_int(&out);
    int sz = 0;
    const int16_t *s = (const int16_t *)proto_read(&out, &sz);
    printf("dmictest: snap1 r=%d running=%d lpib=%x sz=%d\n",
            r, running, (unsigned)lpib, sz);
    if(r == 0 && s != NULL && sz >= 2)
        analyze("snap1", s, sz / 2);
    int16_t rbuf[1024];
    int rn = read(fd, rbuf, sizeof(rbuf));
    printf("dmictest: read n=%d\n", rn);
    if(rn >= 2) analyze("read", rbuf, rn / 2);
    usleep(100000);
    r = dc(0xF6, &in, &out);
    running = proto_read_int(&out);
    lpib = proto_read_int(&out);
    s = (const int16_t *)proto_read(&out, &sz);
    if(r == 0 && s != NULL && sz >= 2)
        analyze("snap2", s, sz / 2);
    r = dc(0x100, &in, &out);
    if(r == 0) {
        int st_run = proto_read_int(&out);
        int produced = proto_read_int(&out);
        int consumed = proto_read_int(&out);
        int lin = proto_read_int(&out);
        printf("dmictest: stats running=%d produced=%d consumed=%d lin=%x\n",
                st_run, produced, consumed, (unsigned)lin);
    }
    r = dc(0xF5, &in, &out);
    printf("dmictest: cap-stop r=%d rc=%d\n", r, proto_read_int(&out));
    close(fd);
    return 0;
}
