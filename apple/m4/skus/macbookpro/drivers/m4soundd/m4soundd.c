/* Apple M4 PCM playback device (/dev/sound0) on AOP/ADMAC/codec/amp. */
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/errno.h>
#include <fcntl.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/vdevice.h>
#include <bsp/bsp_gpio.h>
#include <ewoksys/vfs.h>
#include <ewoksys/proc.h>
#include <ewoksys/proto.h>
#include <ewoksys/klog.h>
#include <bsp/bsp_aop.h>
#include <bsp/bsp_cs42l84.h>
#include <bsp/bsp_tas2764.h>

#define CTRL_PCM_DEV_HW      0xF0
#define CTRL_PCM_DEV_HW_FREE 0xF1
#define CTRL_PCM_DEV_PRPARE  0xF2
#define CTRL_PCM_BUF_AVAIL   0xF3

struct pcm_config {
    int bit_depth;
    int rate;
    int channels;
    int period_size;
    int period_count;
    int start_threshold;
    int stop_threshold;
};

#define SW_RING_BYTES (1024 * 1024)

#define DPA_CMD_OPEN   0x1001
#define DPA_CMD_WRITE  0x1002
#define DPA_CMD_STATUS 0x1003
#define DPA_CMD_STOP   0x1004
static int _speaker_id = -1;
static int _use_dp;
static int _dp_stopped;
static uint64_t _dp_retry_ms;
static int _dp_vol = 100;

static pthread_mutex_t _lock = PTHREAD_MUTEX_INITIALIZER;
static int _occupied_pid;
static int _open_count;
static bool _writer_parked;
static bool _reader_parked;
static int _forced_route = -1; /* -1 auto, 0 cout, 1 spkr */
static int _last_vol = -1;
static int _last_vol_spkr = -1;
static int _muted;
static int _mute_saved_vol = 80;
static vdevice_t* _sound_dev;

static uint8_t* _ring;
static uint32_t _ring_rd, _ring_wr, _ring_used;

static struct pcm_config _cfg;
static int _configured;
static int _prepared;
static int _capture;
static int _use_hpai;
static int _use_spkr;
static int _snd_sleeping;
static uint32_t _in_frame;
static uint32_t _out_rate;
static uint32_t _out_period;
static uint32_t _out_frame;
static uint32_t _out_channels;

static double _rs_prev_l, _rs_prev_r;
static double _rs_t;
static bool _rs_have_prev;
static double _cap_prev;
static double _cap_t;
static bool _cap_have_prev;

static uint32_t ring_avail(void) {
    return SW_RING_BYTES - _ring_used;
}

static uint32_t ring_in_need(void) {
    double ratio = (double)_cfg.rate / (double)_out_rate;
    /* _rs_t before a resampler step can be as large as ratio. */
    return (uint32_t)((2.0 * ratio + 4.0) * _out_frame) + _out_frame;
}

static uint32_t ring_push(const uint8_t* src, uint32_t len) {
    uint32_t avail = ring_avail();
    if (len > avail)
        len = avail;
    if (!len)
        return 0;
    uint32_t first = SW_RING_BYTES - _ring_wr;
    if (first > len)
        first = len;
    memcpy(_ring + _ring_wr, src, first);
    if (len > first)
        memcpy(_ring, src + first, len - first);
    _ring_wr = (_ring_wr + len) % SW_RING_BYTES;
    _ring_used += len;
    return len;
}

static uint32_t ring_pop(uint8_t* dst, uint32_t len) {
    if (len > _ring_used)
        len = _ring_used;
    if (!len)
        return 0;
    uint32_t first = SW_RING_BYTES - _ring_rd;
    if (first > len)
        first = len;
    memcpy(dst, _ring + _ring_rd, first);
    if (len > first)
        memcpy(dst + first, _ring, len - first);
    _ring_rd = (_ring_rd + len) % SW_RING_BYTES;
    _ring_used -= len;
    return len;
}

static void ring_reset(void) {
    _ring_rd = _ring_wr = _ring_used = 0;
}

static void ring_rewind(uint32_t len) {
    if (len > SW_RING_BYTES)
        len = SW_RING_BYTES;
    if (_ring_used + len > SW_RING_BYTES)
        len = SW_RING_BYTES - _ring_used;
    if (!len)
        return;
    _ring_rd = (_ring_rd + SW_RING_BYTES - len) % SW_RING_BYTES;
    _ring_used += len;
}

static int dpa_cmd(int cmd, const void* data, int len, int* out_val) {
    proto_t in, out;
    PF->init(&in);
    if (data && len > 0)
        PF->add(&in, data, (uint32_t)len);
    PF->init(&out);
    int r = dev_cntl("/dev/disp0", cmd, &in, &out);
    int val = -1;
    if (r == 0 && out.size >= 4)
        val = proto_read_int(&out);
    PF->clear(&in);
    PF->clear(&out);
    if (out_val)
        *out_val = val;
    return r;
}

static void display_privacy_set(int on) {
    proto_t in, out;
    PF->init(&in);
    PF->addi(&in, on ? 1 : 0);
    PF->init(&out);
    (void)dev_cntl("/dev/disp0", 0x1007, &in, &out);
    PF->clear(&in);
    PF->clear(&out);
}

static void resampler_reset(void) {
    _rs_have_prev = false;
    _rs_t = 0;
    _rs_prev_l = _rs_prev_r = 0;
    _cap_have_prev = false;
    _cap_t = 0;
    _cap_prev = 0;
}

static int32_t clamp24(double v) {
    if (v > 8388607.0)
        return 8388607;
    if (v < -8388608.0)
        return -8388608;
    return (int32_t)v;
}

static int32_t sample_to_s24(const uint8_t* p, int bytes) {
    if (bytes == 2) {
        int16_t v;
        memcpy(&v, p, 2);
        return (int32_t)v << 8;
    }
    if (bytes == 3) {
        int32_t v = (int32_t)p[0] | ((int32_t)p[1] << 8) | ((int32_t)p[2] << 16);
        if (v & 0x800000)
            v |= ~0xffffff;
        return v;
    }
    int32_t v;
    memcpy(&v, p, 4);
    return v >> 8;
}

static int read_volume_percent(void);
static bool dp_audio_reopen_locked(void);

static void emit_out(double l, double r) {
    int32_t il = clamp24(l);
    int32_t ir = clamp24(r);
    if (_use_dp) {
        if (_dp_vol != 100 && _dp_vol >= 0) {
            il = clamp24((double)il * (double)_dp_vol / 100.0);
            ir = clamp24((double)ir * (double)_dp_vol / 100.0);
        }
        int16_t sl = (int16_t)(il >> 8);
        int16_t sr = (int16_t)(ir >> 8);
        uint8_t f[4];
        memcpy(f, &sl, 2);
        memcpy(f + 2, &sr, 2);
        ring_push(f, 4);
        return;
    }
    uint32_t frame[6];
    if (_out_channels == 2) {
        frame[0] = (uint32_t)il & 0xffffffu;
        frame[1] = (uint32_t)ir & 0xffffffu;
    } else if (_out_channels == 6) {
        /* J604 AOP speaker slots: LW1 0, RW1 1, LW2 2, RW2 3, LT 4, RT 5. */
        frame[0] = (uint32_t)il & 0xffffffu;
        frame[1] = (uint32_t)ir & 0xffffffu;
        frame[2] = frame[0];
        frame[3] = frame[1];
        frame[4] = frame[0];
        frame[5] = frame[1];
    } else {
        uint32_t m = ((uint32_t)((il + ir) / 2)) & 0xffffffu;
        for (int i = 0; i < 6; i++)
            frame[i] = m;
    }
    ring_push((const uint8_t*)frame, _out_frame);
}

static uint32_t convert_input(const uint8_t* src, uint32_t bytes) {
    if (!_configured || !_in_frame)
        return 0;
    uint32_t frames = bytes / _in_frame;
    if (!frames)
        return 0;
    int bytes_per_sample = _cfg.bit_depth / 8;
    int channels = _cfg.channels;
    double ratio = (double)_cfg.rate / (double)_out_rate;
    uint32_t done_frames = 0;

    for (uint32_t f = 0; f < frames; f++) {
        uint32_t need_out = (uint32_t)((_rs_t + ratio + 4.0) * _out_frame) + _out_frame;
        if (ring_avail() < need_out)
            break;
        const uint8_t* fp = src + f * _in_frame;
        double l = sample_to_s24(fp, bytes_per_sample);
        double r = channels > 1 ? sample_to_s24(fp + bytes_per_sample, bytes_per_sample) : l;
        if (!_rs_have_prev) {
            _rs_prev_l = l;
            _rs_prev_r = r;
            _rs_t = 0.0;
            _rs_have_prev = true;
            emit_out(l, r);
            _rs_t += ratio;
        } else {
            while (_rs_t <= 1.0) {
                double a = _rs_t;
                emit_out(_rs_prev_l + (l - _rs_prev_l) * a,
                         _rs_prev_r + (r - _rs_prev_r) * a);
                _rs_t += ratio;
            }
            _rs_prev_l = l;
            _rs_prev_r = r;
            _rs_t -= 1.0;
        }
        done_frames++;
    }
    return done_frames * _in_frame;
}

static void capture_emit_sample(double v, int sb, int ch, uint8_t* out, uint32_t* outlen) {
    int32_t s24 = clamp24(v);
    uint8_t* dst = out + *outlen;
    for (int c = 0; c < ch; c++) {
        if (sb == 2) {
            int16_t sv = (int16_t)(s24 >> 8);
            memcpy(dst + c * sb, &sv, 2);
        } else if (sb == 3) {
            uint8_t* p = dst + c * sb;
            p[0] = (uint8_t)(s24 & 0xff);
            p[1] = (uint8_t)((s24 >> 8) & 0xff);
            p[2] = (uint8_t)((s24 >> 16) & 0xff);
        } else {
            uint32_t uv = ((uint32_t)s24) << 8;
            memcpy(dst + c * sb, &uv, 4);
        }
    }
    *outlen += (uint32_t)(sb * ch);
}

static int caproute_is_intmic(void) {
    int fd = open("/tmp/m4soundd.caproute", O_RDONLY);
    if (fd < 0)
        return 0;
    char b[32];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return 0;
    return strstr(b, "intmic") != NULL || strstr(b, "hpai") != NULL;
}

static void capture_feeder_hpai(void) {
    static uint8_t outbuf[0x4000];
    for (;;) {
        uint8_t* src = NULL;
        int pi = bsp_aop_hpai_capture_stream_pop(&src);
        if (pi == -2)
            display_privacy_set(0);
        if (pi < 0 || !src)
            break;
        uint32_t period = bsp_aop_hpai_capture_stream_period_bytes();
        uint32_t frames = period / 12u; /* 3ch float32, 48 kHz */
        uint32_t outlen = 0;
        int sb = _cfg.bit_depth / 8;
        int ch = _cfg.channels;
        double ratio = 48000.0 / (double)_cfg.rate;
        uint32_t frame_bytes = (uint32_t)(sb * ch);
        uint32_t max_out = (uint32_t)(1.0 / ratio) + 2u;
        uint32_t reserve = max_out * frame_bytes;
        if (reserve > sizeof(outbuf))
            reserve = sizeof(outbuf);
        for (uint32_t i = 0; i < frames; i++) {
            const uint8_t* fp = src + i * 12u;
            float f[3];
            memcpy(f, fp, sizeof(f));
            double sum = 0.0;
            for (int c = 0; c < 3; c++) {
                double v = (double)f[c];
                if (v != v)
                    v = 0.0;
                if (v > 1.0) v = 1.0;
                if (v < -1.0) v = -1.0;
                sum += v;
            }
            double cur = (sum / 3.0) * 8388607.0;
            if (outlen + reserve > sizeof(outbuf)) {
                ring_push(outbuf, outlen);
                outlen = 0;
            }
            if (!_cap_have_prev) {
                _cap_prev = cur;
                _cap_t = 0.0;
                _cap_have_prev = true;
                capture_emit_sample(cur, sb, ch, outbuf, &outlen);
                _cap_t += ratio;
            } else {
                while (_cap_t <= 1.0) {
                    double a = _cap_t;
                    capture_emit_sample(_cap_prev + (cur - _cap_prev) * a,
                            sb, ch, outbuf, &outlen);
                    _cap_t += ratio;
                }
                _cap_prev = cur;
                _cap_t -= 1.0;
            }
        }
        if (outlen)
            ring_push(outbuf, outlen);
    }
}

static void capture_feeder_once(void) {
    if (_use_hpai) {
        capture_feeder_hpai();
        return;
    }
    static uint8_t outbuf[0x4000];
    for (;;) {
        uint8_t* src = NULL;
        int pi = bsp_aop_capture_stream_pop(&src);
        if (pi < 0 || !src)
            break;
        uint32_t period = bsp_aop_capture_stream_period_bytes();
        uint32_t frames = period / 4u; /* 1ch, 24-in-32 @ 48 kHz */
        uint32_t outlen = 0;
        int sb = _cfg.bit_depth / 8;
        int ch = _cfg.channels;
        double ratio = 48000.0 / (double)_cfg.rate;
        uint32_t frame_bytes = (uint32_t)(sb * ch);
        /* At high capture output rates one 48 kHz input period expands to
         * many output frames (up to 4x at 192 kHz); flush partial output to
         * the ring instead of dropping the rest of the period when outbuf is
         * full. */
        uint32_t max_out = (uint32_t)(1.0 / ratio) + 2u;
        uint32_t reserve = max_out * frame_bytes;
        if (reserve > sizeof(outbuf))
            reserve = sizeof(outbuf);
        for (uint32_t i = 0; i < frames; i++) {
            int32_t raw = (int32_t)(*(const uint32_t*)(src + i * 4u) & 0xffffffu);
            if (raw & 0x800000)
                raw |= ~0xffffff;
            double cur = (double)raw;
            if (outlen + reserve > sizeof(outbuf)) {
                ring_push(outbuf, outlen);
                outlen = 0;
            }
            if (!_cap_have_prev) {
                _cap_prev = cur;
                _cap_t = 0.0;
                _cap_have_prev = true;
                capture_emit_sample(cur, sb, ch, outbuf, &outlen);
                _cap_t += ratio;
            } else {
                while (_cap_t <= 1.0) {
                    double a = _cap_t;
                    capture_emit_sample(_cap_prev + (cur - _cap_prev) * a,
                            sb, ch, outbuf, &outlen);
                    _cap_t += ratio;
                }
                _cap_prev = cur;
                _cap_t -= 1.0;
            }
        }
        if (outlen)
            ring_push(outbuf, outlen);
    }
}

static void dp_feeder_once(void) {
    static uint8_t chunk[8192];
    if (_dp_stopped)
        return;
    for (;;) {
        uint32_t want = _ring_used;
        if (!want)
            return;
        if (want > sizeof(chunk))
            want = (uint32_t)sizeof(chunk);
        want &= ~3u;
        if (!want)
            return;
        uint32_t got = ring_pop(chunk, want);
        if (!got)
            return;
        int accepted = -1;
        if (dpa_cmd(DPA_CMD_WRITE, chunk, (int)got, &accepted) != 0 ||
                accepted < 0) {
            ring_rewind(got);
            /* The link was reset or the endpoint terminated.  Stop the old
             * displayd-side stream and let the feeder retry DPA_CMD_OPEN. */
            int dummy = 0;
            (void)dpa_cmd(DPA_CMD_STOP, NULL, 0, &dummy);
            _dp_stopped = 1;
            _dp_retry_ms = kernel_tic_ms(0) + 2000ULL;
            return;
        }
        if ((uint32_t)accepted < got)
            ring_rewind(got - (uint32_t)accepted);
        if (accepted == 0 || (uint32_t)accepted < got)
            return;
    }
}

static void feeder_once(void) {
    if (!_configured || !_ring)
        return;
    if (_use_dp) {
        if (!_snd_sleeping && !_dp_stopped)
            dp_feeder_once();
        return;
    }
    bsp_aop_audio_stream_service();
    static uint8_t period_buf[0x8000];
    uint32_t period = _out_period;
    if (period > sizeof(period_buf))
        period = (uint32_t)sizeof(period_buf);
    for (;;) {
        uint8_t* dst = NULL;
        int pi = bsp_aop_audio_stream_pop_free(&dst);
        if (pi < 0 || !dst)
            break;
        uint32_t got = ring_pop(period_buf, period);
        memcpy(dst, period_buf, got);
        if (got < _out_period)
            memset(dst + got, 0, _out_period - got);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

static int hw_params_locked(const struct pcm_config* cfg);
static void apply_volume_percent(int prefer_spkr);

static void write_volume_percent(int vol) {
    if (vol < 0)
        vol = 0;
    if (vol > 100)
        vol = 100;
    int fd = open("/tmp/m4soundd.volume", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[16];
    int n = snprintf(b, sizeof(b), "%d\n", vol);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static void remote_button_once(void) {
    for (int n = 0; n < 16; n++) {
        int btn = bsp_cs42l84_remote_poll();
        if (btn <= 0)
            break;
        if (btn & BSP_CS42L84_BTN_PLAYPAUSE)
            slog("m4soundd: headset play/pause\n");
        int delta = 0;
        if (btn & BSP_CS42L84_BTN_VOL_UP)
            delta += 5;
        if (btn & BSP_CS42L84_BTN_VOL_DOWN)
            delta -= 5;
        if (delta) {
            int cur = read_volume_percent();
            if (cur < 0)
                cur = 80; /* matches TAS2764 -20 dB default (DVC 0xa1) */
            int nv = cur + delta;
            if (nv < 0)
                nv = 0;
            if (nv > 100)
                nv = 100;
            write_volume_percent(nv);
            slog("m4soundd: headset volume %d%%\n", nv);
            if (_configured && !_capture)
                apply_volume_percent(_use_spkr);
        }
    }
}

static void* feeder_thread(void* arg) {
    (void)arg;
    uint32_t fault_tick = 0;
    int amp_fault_hold = 0;
    uint64_t remote_ms = 0;
    for (;;) {
        usleep(_configured ? 2000 : 20000);
        bool wake_wr = false, wake_rd = false;
        pthread_mutex_lock(&_lock);
        uint64_t now_ms = kernel_tic_ms(0);
        if (now_ms - remote_ms >= 30ULL) {
            remote_ms = now_ms;
            if (!_snd_sleeping)
                remote_button_once();
        }
        if (_configured && _ring && _use_dp && _dp_stopped &&
                !_snd_sleeping && now_ms >= _dp_retry_ms) {
            if (!dp_audio_reopen_locked())
                _dp_retry_ms = now_ms + 2000ULL;
        }
        if (_configured && _ring) {
            if (_capture) {
                capture_feeder_once();
            } else if (!_snd_sleeping) {
                feeder_once();
                if ((++fault_tick % 100u) == 0) {
                    if (_forced_route < 0) {
                        bsp_cs42l84_info_t ci;
                        memset(&ci, 0, sizeof(ci));
                        if (bsp_cs42l84_init(&ci) == 0) {
                            int want_spkr = ci.plugged ? 0 : 1;
                            if (want_spkr != _use_spkr) {
                                struct pcm_config cp;
                                memcpy(&cp, &_cfg, sizeof(cp));
                                slog("m4soundd: hotplug route -> %s\n",
                                        want_spkr ? "spkr" : "cout");
                                if (hw_params_locked(&cp) != 0)
                                    slog("m4soundd: hotplug route reopen failed\n");
                            }
                        }
                    }
                    if (_use_dp) {
                        int dv = read_volume_percent();
                        if (dv >= 0 && dv != _dp_vol) {
                            _dp_vol = dv;
                            slog("m4soundd: dp volume %d%%\n", dv);
                        }
                    } else {
                        apply_volume_percent(_use_spkr);
                    }
                    if (_use_spkr) {
                        uint8_t fl[6];
                        if (bsp_tas2764_read_faults(fl) == 0) {
                            if (fl[0] & 0x03u) {
                                /* J604 apple,sdz-group-fail-closed: over-temp /
                                 * over-current shuts the whole SDZ group down
                                 * until reload. */
                                if (!bsp_tas2764_group_failed()) {
                                    bsp_tas2764_group_fail();
                                    slog("m4soundd: TAS2764 group fault ltch0=%02x, SDZ failed closed\n",
                                            fl[0]);
                                }
                                amp_fault_hold = 0;
                            } else if (amp_fault_hold > 0 &&
                                    --amp_fault_hold == 0) {
                                if (bsp_tas2764_set_unmuted(1) == 0)
                                    slog("m4soundd: TAS2764 fault cleared, amp resumed\n");
                            }
                        }
                    }
                }
            }
        }
        if (!_use_spkr || !_configured)
            amp_fault_hold = 0;
        if (_writer_parked &&
                (!_configured || _capture || !_ring ||
                 ring_avail() >= ring_in_need())) {
            wake_wr = true;
            _writer_parked = false;
        }
        if (_reader_parked &&
                (!_configured || !_capture || !_ring ||
                 _ring_used >= _in_frame)) {
            wake_rd = true;
            _reader_parked = false;
        }
        pthread_mutex_unlock(&_lock);
        if (wake_wr && _sound_dev != NULL)
            vfs_wakeup(_sound_dev->mnt_info.node, VFS_EVT_WR);
        if (wake_rd && _sound_dev != NULL)
            vfs_wakeup(_sound_dev->mnt_info.node, VFS_EVT_RD);
    }
    return NULL;
}

static void drain_locked(void) {
    if (_use_dp) {
        uint64_t start = 0, now = 0;
        kernel_tic_nsec(&start);
        while (_configured && _ring && _ring_used > 0) {
            dp_feeder_once();
            if (_dp_stopped)
                break;
            kernel_tic_nsec(&now);
            if (now - start > 15000000000ULL)
                break;
            usleep(1000);
        }
        for (int i = 0; i < 400; i++) {
            int pend = -1;
            if (dpa_cmd(DPA_CMD_STATUS, NULL, 0, &pend) != 0 || pend <= 0)
                break;
            usleep(5000);
        }
        usleep(400000);
        return;
    }
    uint64_t start = 0, now = 0;
    kernel_tic_nsec(&start);
    while (_configured && _ring && _ring_used > 0) {
        feeder_once();
        kernel_tic_nsec(&now);
        if (now - start > 3000000000ULL)
            break;
        usleep(1000);
    }
    /* Let descriptors already queued in hardware play out behind silence. */
    for (int i = 0; i < 60; i++) {
        feeder_once();
        usleep(2000);
    }
}

static void close_stream_locked(void) {
    if (_configured) {
        if (_capture) {
            if (_use_hpai) {
                bsp_aop_hpai_capture_stream_close();
                display_privacy_set(0);
            } else
                bsp_aop_capture_stream_close();
            _use_hpai = 0;
        } else {
            if (_ring)
                drain_locked();
            if (_use_dp) {
                int dummy = 0;
                dpa_cmd(DPA_CMD_STOP, NULL, 0, &dummy);
            } else {
                bsp_aop_audio_stream_close();
            }
        }
        _configured = 0;
        _capture = 0;
    }
    if (_ring) {
        free(_ring);
        _ring = NULL;
    }
    _prepared = 0;
    _in_frame = 0;
    _out_period = _out_frame = _out_channels = 0;
    _use_dp = 0;
    _dp_stopped = 0;
    _dp_retry_ms = 0;
    _dp_vol = 100;
    _use_spkr = 0;
    _forced_route = -1;
    _last_vol = -1;
    _last_vol_spkr = -1;
}

static int read_volume_percent(void) {
    int fd = open("/tmp/m4soundd.volume", O_RDONLY);
    if (fd < 0)
        return -1;
    char b[16];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return -1;
    int v = atoi(b);
    if (v < 0)
        v = 0;
    if (v > 100)
        v = 100;
    return v;
}

static void apply_volume_percent(int prefer_spkr) {
    if (_use_dp)
        return;
    int vol = read_volume_percent();
    if (vol < 0)
        return;
    if (vol == _last_vol && prefer_spkr == _last_vol_spkr)
        return;
    int applied = 0;
    if (prefer_spkr) {
        /* TAS2764 DVC: 1..201 (-100dB..0dB), default 0xa1 is -20dB. */
        int dvc = 1 + (vol * 200) / 100;
        applied = bsp_tas2764_set_volume((uint8_t)dvc) == 0;
    } else {
        /* CS42L84 DAC: signed 9-bit code, 2 codes/dB; 0 = 0dB, -40 = -20dB. */
        int db = ((100 - vol) * 40 + 50) / 100;
        int code = -(db * 2);
        applied = bsp_cs42l84_set_dac_volume((uint16_t)(code & 0x1ff)) == 0;
    }
    if (applied) {
        _last_vol = vol;
        _last_vol_spkr = prefer_spkr;
        slog("m4soundd: volume %d%% -> %s\n", vol,
                prefer_spkr ? "spkr" : "cout");
    }
}

static int hw_params_locked(const struct pcm_config* cfg) {
    if (!cfg || cfg->bit_depth < 16 || cfg->bit_depth > 32 ||
        (cfg->bit_depth % 8) || cfg->channels < 1 || cfg->channels > 2 ||
        cfg->rate < 8000 || cfg->rate > 192000)
        return -EINVAL;
    int want_capture = _capture;
    close_stream_locked();
    _capture = want_capture;
    memset(&_cfg, 0, sizeof(_cfg));
    memcpy(&_cfg, cfg, sizeof(_cfg));
    _in_frame = (uint32_t)(_cfg.channels * (_cfg.bit_depth / 8));

    if (_capture) {
        if (_cfg.rate < 8000 || _cfg.rate > 192000 ||
            _cfg.channels < 1 || _cfg.channels > 2 ||
            (_cfg.bit_depth != 16 && _cfg.bit_depth != 24 && _cfg.bit_depth != 32))
            return -EINVAL;
        _use_hpai = caproute_is_intmic();
        if (_use_hpai)
            display_privacy_set(1);
        int cr = _use_hpai ? bsp_aop_hpai_capture_stream_open()
                : bsp_aop_capture_stream_open();
        if (cr != 0 && _use_hpai) {
            slog("m4soundd: intmic capture open failed %d, using jack\n", cr);
            display_privacy_set(0);
            _use_hpai = 0;
            cr = bsp_aop_capture_stream_open();
        }
        if (cr != 0) {
            slog("m4soundd: capture stream open failed %d\n", cr);
            return cr;
        }
        if (!_ring)
            _ring = (uint8_t*)malloc(SW_RING_BYTES);
        if (!_ring) {
            if (_use_hpai) {
                bsp_aop_hpai_capture_stream_close();
                display_privacy_set(0);
                _use_hpai = 0;
            } else {
                bsp_aop_capture_stream_close();
            }
            return -ENOMEM;
        }
        ring_reset();
        resampler_reset();
        _configured = 1;
        _prepared = 1;
        _capture = 1;
        slog("m4soundd: capture %d Hz %d-bit %dch opened\n",
                _cfg.rate, _cfg.bit_depth, _cfg.channels);
        int lfd = open("/tmp/m4soundd.last", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (lfd >= 0) {
            char lb[48];
            int ln = snprintf(lb, sizeof(lb), "capture %u\n", _cfg.rate);
            (void)write(lfd, lb, (size_t)ln);
            close(lfd);
        }
        return 0;
    }

    int prefer_spkr = 1;
    bsp_cs42l84_info_t ci;
    memset(&ci, 0, sizeof(ci));
    if (bsp_cs42l84_init(&ci) == 0 && ci.plugged)
        prefer_spkr = 0;
    int forced = -1;
    int rfd = open("/tmp/m4soundd.route", O_RDONLY);
    if (rfd >= 0) {
        char rb[16];
        memset(rb, 0, sizeof(rb));
        int rn = (int)read(rfd, rb, sizeof(rb) - 1);
        close(rfd);
        if (rn > 0) {
            if (strstr(rb, "cout"))
                forced = 0;
            else if (strstr(rb, "spkr"))
                forced = 1;
            else if (strstr(rb, "dp"))
                forced = 2;
            else if (strstr(rb, "auto"))
                forced = 3;
        }
    }
    int auto_route = 0;
    if (forced == 3) {
        auto_route = 1;
        forced = prefer_spkr ? 2 : 0;
    }
    if (forced == 2) {
        int period = -1;
        if (dpa_cmd(DPA_CMD_OPEN, NULL, 0, &period) != 0 || period <= 0) {
            if (!auto_route) {
                slog("m4soundd: DP audio open failed\n");
                return -EIO;
            }
            slog("m4soundd: auto route DP unavailable, using spkr\n");
            forced = 1;
            prefer_spkr = 1;
        } else {
        _forced_route = 2;
        _use_dp = 1;
        int dv0 = read_volume_percent();
        _dp_vol = dv0 >= 0 ? dv0 : 100;
        _use_spkr = 0;
        _out_rate = 48000;
        _out_period = (uint32_t)period;
        _out_frame = 4;
        _out_channels = 2;
        if (!_ring)
            _ring = (uint8_t*)malloc(SW_RING_BYTES);
        if (!_ring) {
            int dummy = 0;
            dpa_cmd(DPA_CMD_STOP, NULL, 0, &dummy);
            _use_dp = 0;
            _configured = 0;
            return -ENOMEM;
        }
        ring_reset();
        resampler_reset();
        _configured = 1;
        _prepared = 1;
        slog("m4soundd: hw %d Hz %d-bit %dch -> dp period=%u\n",
                _cfg.rate, _cfg.bit_depth, _cfg.channels, _out_period);
        int lfd = open("/tmp/m4soundd.last", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (lfd >= 0) {
            char lb[48];
            int ln = snprintf(lb, sizeof(lb), "dp 48000\n");
            (void)write(lfd, lb, (size_t)ln);
            close(lfd);
        }
        return 0;
        }
    }
    if (forced >= 0)
        prefer_spkr = forced;
    _forced_route = forced;

    _out_rate = (!prefer_spkr && _cfg.rate == 96000) ? 96000u : 48000u;
    int r = bsp_aop_audio_stream_open_rate(prefer_spkr, _out_rate);
    if (r != 0) {
        prefer_spkr = !prefer_spkr;
        _out_rate = 48000u;
        r = bsp_aop_audio_stream_open_rate(prefer_spkr, _out_rate);
    }
    if (r != 0)
        return -EIO;
    _use_spkr = prefer_spkr;
    _out_period = bsp_aop_audio_stream_period_bytes();
    _out_frame = bsp_aop_audio_stream_frame_bytes();
    _out_channels = bsp_aop_audio_stream_channels();
    if (!_ring)
        _ring = (uint8_t*)malloc(SW_RING_BYTES);
    if (!_ring) {
        bsp_aop_audio_stream_close();
        _configured = 0;
        return -ENOMEM;
    }
    ring_reset();
    resampler_reset();
    _configured = 1;
    _prepared = 1;
    apply_volume_percent(_use_spkr);
    slog("m4soundd: hw %d Hz %d-bit %dch -> %s period=%u\n",
            _cfg.rate, _cfg.bit_depth, _cfg.channels,
            _use_spkr ? "spkr" : "cout", _out_period);
    int lfd = open("/tmp/m4soundd.last", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (lfd >= 0) {
        char lb[64];
        int ln = snprintf(lb, sizeof(lb), "%s %u\n",
                _use_spkr ? "spkr" : "cout", _out_rate);
        (void)write(lfd, lb, (size_t)ln);
        close(lfd);
    }
    return 0;
}

static int sound_open(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        int oflag, void* p) {
    (void)dev; (void)fd; (void)info; (void)oflag; (void)p;
    from_pid = proc_getpid(from_pid);
    pthread_mutex_lock(&_lock);
    if (_open_count > 0 && _occupied_pid != from_pid) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    if (_open_count == 0)
        _capture = ((oflag & O_ACCMODE) == O_RDONLY) ? 1 : 0;
    _occupied_pid = from_pid;
    _open_count++;
    pthread_mutex_unlock(&_lock);
    return 0;
}

static int sound_close(vdevice_t* dev, int fd, int from_pid, uint32_t node,
        fsinfo_t* info, void* p) {
    (void)dev; (void)fd; (void)node; (void)info; (void)p;
    from_pid = proc_getpid(from_pid);
    pthread_mutex_lock(&_lock);
    if (_occupied_pid != from_pid || _open_count <= 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    if (--_open_count == 0) {
        close_stream_locked();
        _occupied_pid = 0;
    }
    pthread_mutex_unlock(&_lock);
    return 0;
}

static int sound_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)node; (void)offset; (void)p;
    from_pid = proc_getpid(from_pid);
    if (size <= 0)
        return -1;
    pthread_mutex_lock(&_lock);
    if (_occupied_pid != from_pid || !_configured || !_capture) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    uint32_t want = (uint32_t)size;
    if (_in_frame)
        want -= want % _in_frame;
    if (want == 0) {
        pthread_mutex_unlock(&_lock);
        return 0;
    }
    uint32_t n = ring_pop((uint8_t*)buf, want);
    if (n == 0 && _configured && _capture) {
        _reader_parked = true;
        pthread_mutex_unlock(&_lock);
        return VFS_ERR_RETRY;
    }
    pthread_mutex_unlock(&_lock);
    return (int)n;
}

static int sound_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        const void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)node; (void)offset; (void)p;
    from_pid = proc_getpid(from_pid);
    if (size <= 0)
        return -1;
    pthread_mutex_lock(&_lock);
    if (_occupied_pid != from_pid || !_configured || _capture) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    if (_in_frame == 0 || (uint32_t)size < _in_frame) {
        pthread_mutex_unlock(&_lock);
        return 0;
    }
    uint32_t total = convert_input((const uint8_t*)buf, (uint32_t)size);
    if (total == 0) {
        _writer_parked = true;
        pthread_mutex_unlock(&_lock);
        return VFS_ERR_RETRY;
    }
    pthread_mutex_unlock(&_lock);
    return (int)total;
}

static uint32_t sound_check_poll_events(vdevice_t* dev, int fd, int from_pid,
        fsinfo_t* info, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    uint32_t events = 0;
    pthread_mutex_lock(&_lock);
    if (_configured && _ring) {
        if (!_capture && ring_avail() >= ring_in_need())
            events |= VFS_EVT_WR;
        if (_capture && _ring_used >= _in_frame)
            events |= VFS_EVT_RD;
    }
    pthread_mutex_unlock(&_lock);
    return events;
}

static int sound_dev_cntl(vdevice_t* dev, int from_pid, int cmd, proto_t* in,
        proto_t* ret, void* p) {
    (void)dev; (void)p;
    struct pcm_config cfg;
    int result = 0;
    from_pid = proc_getpid(from_pid);
    pthread_mutex_lock(&_lock);
    if (_occupied_pid != from_pid) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    switch (cmd) {
    case CTRL_PCM_DEV_HW:
        memset(&cfg, 0, sizeof(cfg));
        if (in && in->size >= (int)sizeof(cfg))
            proto_read_to(in, &cfg, sizeof(cfg));
        result = hw_params_locked(&cfg);
        break;
    case CTRL_PCM_DEV_HW_FREE:
        close_stream_locked();
        result = 0;
        break;
    case CTRL_PCM_DEV_PRPARE:
        if (!_configured) {
            result = -EIO;
        } else {
            ring_reset();
            resampler_reset();
            _prepared = 1;
            result = 0;
        }
        break;
    case CTRL_PCM_BUF_AVAIL: {
        if (!_configured) {
            result = -1;
            break;
        }
        if (_capture) {
            result = (int)_ring_used;
            break;
        }
        double ratio = (double)_cfg.rate / (double)_out_rate;
        double out_per_in = ratio * (double)_out_frame / (double)_in_frame;
        uint32_t free_out = ring_avail();
        uint32_t reserve = _out_frame * 4u;
        if (free_out <= reserve) {
            result = 0;
            break;
        }
        uint32_t in_bytes = (uint32_t)((double)(free_out - reserve) / out_per_in);
        in_bytes -= in_bytes % _in_frame;
        result = (int)in_bytes;
        break;
    }
    default:
        result = -1;
        break;
    }
    pthread_mutex_unlock(&_lock);
    PF->addi(ret, result);
    return 0;
}

static char* sound_reply(const char* s) {
    char* ret = (char*)malloc(strlen(s) + 1);
    if (ret != NULL)
        strcpy(ret, s);
    return ret;
}

static bool dp_audio_reopen_locked(void) {
    int period = -1;
    if (dpa_cmd(DPA_CMD_OPEN, NULL, 0, &period) != 0 || period <= 0)
        return false;
    _out_period = (uint32_t)period;
    ring_reset();
    resampler_reset();
    _last_vol = -1;
    _dp_vol = read_volume_percent();
    if (_dp_vol < 0)
        _dp_vol = 100;
    _dp_stopped = 0;
    _dp_retry_ms = 0;
    slog("m4soundd: DP audio reopened period=%u\n", (unsigned)_out_period);
    return true;
}

static char* sound_dev_cmd(vdevice_t* dev, int from_pid, int argc,
        char** argv, void* p) {
    (void)dev; (void)from_pid; (void)p;
    if (argc <= 0 || !argv || !argv[0])
        return NULL;
    if (!strcmp(argv[0], "help"))
        return sound_reply("usage: devcmd /dev/sound0 volume [status|mute|up|down|0-100]|sleep|wake|status|help\n");
    if (!strcmp(argv[0], "volume")) {
        pthread_mutex_lock(&_lock);
        int cur = read_volume_percent();
        if (cur < 0)
            cur = 80;
        if (argc >= 2 && argv[1] != NULL && strcmp(argv[1], "status") != 0) {
            int nv = cur;
            if (!strcmp(argv[1], "mute")) {
                if (_muted || cur == 0) {
                    _muted = 0;
                    nv = _mute_saved_vol > 0 ? _mute_saved_vol : 80;
                } else {
                    _mute_saved_vol = cur;
                    _muted = 1;
                    nv = 0;
                }
            } else if (!strcmp(argv[1], "up") || !strcmp(argv[1], "down")) {
                int step = (argc >= 3 && argv[2] != NULL) ? atoi(argv[2]) : 5;
                if (step <= 0)
                    step = 5;
                _muted = 0;
                nv = cur + (!strcmp(argv[1], "up") ? step : -step);
            } else {
                nv = atoi(argv[1]);
                _muted = (nv <= 0) ? 1 : 0;
            }
            if (nv < 0)
                nv = 0;
            if (nv > 100)
                nv = 100;
            write_volume_percent(nv);
            cur = nv;
            if (_configured && !_capture && !_snd_sleeping) {
                if (_use_dp) {
                    _dp_vol = nv;
                } else {
                    _last_vol = -1;
                    apply_volume_percent(_use_spkr);
                }
            }
            slog("m4soundd: volume %d%% (muted=%d)\n", nv, _muted);
        }
        int muted = _muted || cur == 0;
        pthread_mutex_unlock(&_lock);
        char buf[64];
        snprintf(buf, sizeof(buf), "volume=%d%% muted=%d\n", cur, muted);
        return sound_reply(buf);
    }
    if (!strcmp(argv[0], "status")) {
        char buf[192];
        pthread_mutex_lock(&_lock);
        const char* route = _use_dp ? "dp" : (_use_spkr ? "spkr" : "codec");
        int configured = _configured;
        int capture = _capture;
        int use_hpai = _use_hpai;
        int sleeping = _snd_sleeping;
        int dp_stopped = _dp_stopped;
        uint32_t out_rate = _out_rate;
        uint32_t out_period = _out_period;
        pthread_mutex_unlock(&_lock);
        int vol = read_volume_percent();
        if (vol < 0)
            vol = 80;
        snprintf(buf, sizeof(buf),
                "sound: configured=%d capture=%d hpai=%d route=%s sleeping=%d "
                "dp_stopped=%d rate=%u period=%u speaker_id=%d volume=%d%%\n",
                configured, capture, use_hpai, route, sleeping, dp_stopped,
                (unsigned)out_rate, (unsigned)out_period, _speaker_id, vol);
        return sound_reply(buf);
    }
    if (!strcmp(argv[0], "sleep")) {
        pthread_mutex_lock(&_lock);
        _snd_sleeping = 1;
        if (_configured && !_capture && !_use_dp) {
            if (_use_spkr)
                bsp_tas2764_set_unmuted(0);
            else
                bsp_cs42l84_mute();
        } else if (_configured && !_capture && _use_dp && !_dp_stopped) {
            int dummy = 0;
            if (dpa_cmd(DPA_CMD_STOP, NULL, 0, &dummy) == 0)
                _dp_stopped = 1;
            else
                slog("m4soundd: DP audio stop on sleep failed\n");
        }
        pthread_mutex_unlock(&_lock);
        return sound_reply("sleeping\n");
    }
    if (!strcmp(argv[0], "wake")) {
        pthread_mutex_lock(&_lock);
        if (_snd_sleeping) {
            _snd_sleeping = 0;
            if (_configured && !_capture && !_use_dp) {
                if (_use_spkr)
                    bsp_tas2764_set_unmuted(1);
                else
                    (void)bsp_cs42l84_unmute_rate(_out_rate);
                _last_vol = -1;
                _last_vol_spkr = -1;
                apply_volume_percent(_use_spkr);
            } else if (_dp_stopped && _configured && !_capture && _use_dp) {
                if (!dp_audio_reopen_locked()) {
                    _dp_retry_ms = kernel_tic_ms(0) + 2000ULL;
                    slog("m4soundd: DP audio reopen on wake failed, retrying\n");
                }
            }
        }
        pthread_mutex_unlock(&_lock);
        return sound_reply("awake\n");
    }
    return NULL;
}

int main(int argc, char** argv) {
    const char* mnt = argc > 1 ? argv[1] : "/dev/sound0";
    /* J604 ADT function-speaker-id0/1: pinctrl_ap GPIO4/13.  bsp_gpio
     * flattens nub(32) -> smc(18) -> aop(57) before pinctrl_ap. */
    enum { SPEAKER_ID0_GPIO = 107 + 4, SPEAKER_ID1_GPIO = 107 + 13 };
    bsp_gpio_config(SPEAKER_ID0_GPIO, 0);
    bsp_gpio_config(SPEAKER_ID1_GPIO, 0);
    _speaker_id = (bsp_gpio_read(SPEAKER_ID0_GPIO) ? 1 : 0) |
            (bsp_gpio_read(SPEAKER_ID1_GPIO) ? 2 : 0);
    slog("m4soundd: speaker-id=%d\n", _speaker_id);
    pthread_t tid;
    if (pthread_create(&tid, NULL, feeder_thread, NULL) != 0)
        return 1;
    pthread_detach(tid);

    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "m4-sound");
    dev.open = sound_open;
    dev.close = sound_close;
    dev.write = sound_write;
    dev.read = sound_read;
    dev.dev_cntl = sound_dev_cntl;
    dev.check_poll_events = sound_check_poll_events;
    dev.cmd = sound_dev_cmd;
    _sound_dev = &dev;
    return device_run(&dev, mnt, FS_TYPE_CHAR, 0666, false);
}
