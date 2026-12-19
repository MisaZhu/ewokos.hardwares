#include <ewoksys/vdevice.h>
#include <ewoksys/proto.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

struct pcm_config {
    int bit_depth, rate, channels, period_size, period_count;
    int start_threshold, stop_threshold;
};

static const char *g_path = "/dev/sound0";

static int dc(int cmd, proto_t *in, proto_t *out) {
    PF->init(in);
    PF->init(out);
    return dev_cntl(g_path, cmd, in, out);
}

static int isqrt64(long long v) {
    unsigned long long x = (unsigned long long)v;
    unsigned long long r = 0, bit = 1ull << 62;
    while(bit > x)
        bit >>= 2;
    while(bit) {
        if(x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (int)r;
}

static void analyze_capture(const char *tag, proto_t *out) {
    int running = proto_read_int(out);
    int lpib = proto_read_int(out);
    int sz = 0;
    const int16_t *s = (const int16_t *)proto_read(out, &sz);
    if(s == NULL || sz < 2) {
        printf("soundtest: cap %s running=%d lpib=%d empty sz=%d\n",
                tag, running, lpib, sz);
        return;
    }
    int samples = sz / 2;
    long long sum = 0, sum2 = 0;
    int min = 32767, max = -32768, nz = 0, zc = 0;
    int16_t prev = s[0];
    for(int i = 0; i < samples; i++) {
        int16_t v = s[i];
        sum += v;
        sum2 += (long long)v * (long long)v;
        if(v < min) min = v;
        if(v > max) max = v;
        if(v != 0) nz++;
        if(i > 0 && ((prev < 0 && v >= 0) || (prev >= 0 && v < 0)))
            zc++;
        prev = v;
    }
    int mean = (int)(sum / samples);
    int rms = isqrt64(sum2 / samples);
    int hz = (zc * 48000) / (2 * samples);
    printf("soundtest: cap %s running=%d lpib=%d samples=%d min=%d max=%d "
           "mean=%d rms=%d nz=%d zc=%d hz=%d\n",
            tag, running, lpib, samples, min, max, mean, rms, nz, zc, hz);
}

static void analyze_raw(const char *tag, const int16_t *s, int samples) {
    long long sum = 0, sum2 = 0;
    int min = 32767, max = -32768, nz = 0, zc = 0;
    int16_t prev = s[0];
    for(int i = 0; i < samples; i++) {
        int16_t v = s[i];
        sum += v;
        sum2 += (long long)v * (long long)v;
        if(v < min) min = v;
        if(v > max) max = v;
        if(v != 0) nz++;
        if(i > 0 && ((prev < 0 && v >= 0) || (prev >= 0 && v < 0)))
            zc++;
        prev = v;
    }
    int mean = (int)(sum / samples);
    int rms = isqrt64(sum2 / samples);
    int hz = (zc * 48000) / (2 * samples);
    printf("soundtest: %s samples=%d min=%d max=%d mean=%d rms=%d "
           "nz=%d zc=%d hz=%d\n",
            tag, samples, min, max, mean, rms, nz, zc, hz);
}

int main(int argc, char **argv) {
    if(argc > 1)
        g_path = argv[1];
    int do_cap = strstr(g_path, "hdmi") == NULL;
    int fd = open(g_path, O_RDWR);
    printf("soundtest: dev=%s open fd=%d\n", g_path, fd);
    if(fd < 0)
        return 1;
    struct pcm_config cfg = {16, 48000, 2, 2048, 4, 0, 0};
    proto_t in, out;
    PF->init(&in);
    PF->init(&out);
    PF->add(&in, &cfg, sizeof(cfg));
    int r = dev_cntl(g_path, 0xF0, &in, &out);
    int cr = proto_read_int(&out);
    printf("soundtest: hw r=%d rc=%d\n", r, cr);

    proto_t out2;
    int cap_ok = 0;
    if(do_cap) {
        r = dc(0xF4, &in, &out2);
        int cap_rc = proto_read_int(&out2);
        printf("soundtest: cap-start r=%d rc=%d\n", r, cap_rc);
        cap_ok = (r == 0 && cap_rc == 0);
        if(cap_ok) {
            usleep(150000);
            r = dc(0xF6, &in, &out2);
            printf("soundtest: cap-snap-ambient r=%d\n", r);
            if(r == 0)
                analyze_capture("ambient", &out2);
            int16_t rbuf[1024];
            int rn = read(fd, rbuf, sizeof(rbuf));
            printf("soundtest: cap-read n=%d\n", rn);
            if(rn >= 2)
                analyze_raw("cap-read", rbuf, rn / 2);
        }
    }

    r = dc(0xF3, &in, &out2);
    printf("soundtest: avail-pre r=%d v=%d\n", r, proto_read_int(&out2));

    r = dc(0xF2, &in, &out2);
    printf("soundtest: prepare r=%d rc=%d\n", r, proto_read_int(&out2));

    r = dc(0xF3, &in, &out2);
    int avail = proto_read_int(&out2);
    printf("soundtest: avail-post r=%d v=%d\n", r, avail);

    uint8_t buf[32768];
    for(int i = 0; i < 8192; i++) {
        int32_t ph = i % 109;
        int16_t v = (int16_t)(((ph * 600) - 32700) / 4);
        buf[4 * i] = (uint8_t)v;
        buf[4 * i + 1] = (uint8_t)(v >> 8);
        buf[4 * i + 2] = (uint8_t)v;
        buf[4 * i + 3] = (uint8_t)(v >> 8);
    }
    int n = write(fd, buf, sizeof(buf));
    printf("soundtest: write n=%d\n", n);
    usleep(80000);
    if(cap_ok) {
        r = dc(0xF6, &in, &out2);
        printf("soundtest: cap-snap-tone r=%d\n", r);
        if(r == 0)
            analyze_capture("tone", &out2);
    }
    usleep(200000);
    r = dc(0x100, &in, &out2);
    if(r == 0) {
        int running = proto_read_int(&out2);
        int written = proto_read_int(&out2);
        int consumed = proto_read_int(&out2);
        int lpib = proto_read_int(&out2);
        printf("soundtest: stats1 running=%d written=%d consumed=%d lpib=%d\n",
                running, written, consumed, lpib);
    }
    usleep(200000);
    r = dc(0x100, &in, &out2);
    if(r == 0) {
        int running = proto_read_int(&out2);
        int written = proto_read_int(&out2);
        int consumed = proto_read_int(&out2);
        int lpib = proto_read_int(&out2);
        printf("soundtest: stats2 running=%d written=%d consumed=%d lpib=%d\n",
                running, written, consumed, lpib);
    }
    if(cap_ok) {
        r = dc(0xF5, &in, &out2);
        printf("soundtest: cap-stop r=%d rc=%d\n", r, proto_read_int(&out2));
    }
    close(fd);
    return 0;
}
