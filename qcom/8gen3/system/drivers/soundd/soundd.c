/*
 * soundd.c - 8gen3 (SC8280XP) sound card driver.
 *
 * The client-facing contract is identical to the ewokos reference sound card
 * (porting.qemu/system/drivers/snd/snd.c): the same CTRL_PCM_* command codes,
 * the same struct pcm_config, the same /dev/sound0 character device, the same
 * open/close/read/write/dev_cntl/loop_step semantics and the same 0..100
 * volume scale, so wavplayer/nesemu and every other standard client work
 * unchanged.
 *
 * The hardware behind it is the LPASS/ADSP/AudioReach/WSA883x chain ported
 * from gaokun-snd (see backend.c and friends).  That DSP graph is fixed at
 * 48 kHz / S16_LE / stereo, so this front end converts whatever the client
 * configured (8/-8/16/24/32 bit, 8k..96k, mono or stereo) into that format.
 *
 * Concurrency follows the native ewokos soundd (hardwares/raspix): a PCM ring
 * plus a feeder thread.  write() never sleeps - when the ring is full it
 * returns VFS_ERR_RETRY and the feeder re-issues vfs_wakeup(VFS_EVT_WR) once
 * there is room again.  All backend state is owned by the feeder thread; the
 * IPC handlers only touch the front-end ring under _snd_lock.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>

#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/vfs.h>

#include "backend.h"
#include "playback.h"

#define UNUSED(v) ((void)(v))
#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define CTRL_PCM_DEV_HW 0xF0
#define CTRL_PCM_DEV_HW_FREE 0xF1
#define CTRL_PCM_DEV_PRPARE 0xF2
#define CTRL_PCM_BUF_AVAIL 0xF3
#define CTRL_PCM_DEV_HW_IN 0xF4
#define CTRL_PCM_DEV_HW_FREE_IN 0xF5
#define CTRL_PCM_DEV_PRPARE_IN 0xF6
#define CTRL_PCM_BUF_AVAIL_IN 0xF7
#define CTRL_PCM_DEV_START_IN 0xFB
#define CTRL_SND_SET_VOLUME 0xF8
#define CTRL_SND_GET_VOLUME 0xF9
#define CTRL_SND_GET_STATS 0xFA

#define SND_RING_MULTIPLIER 8U
#define SND_RING_MIN_BYTES (128U * 1024U)
#define SND_RING_MAX_BYTES (512U * 1024U)
#define SND_FEED_IDLE_US 1000U
#define SND_FEED_DEEP_IDLE_US 20000U

/* One DSP period is 8192 bytes = 2048 stereo S16 frames.  Stop converting at
 * 2000 output frames: a single resampler interval emits at most
 * ceil(48000/rate) <= 6 frames, so the staging buffer never overflows and the
 * submitted chunk always stays inside one period. */
#define SND_OUT_FRAMES 2000U
#define SND_OUT_CAPACITY 2048U
#define RS_ONE (1ULL << 32)

struct pcm_config
{
    int bit_depth;
    int rate;
    int channels;
    int period_size;
    int period_count;
    int start_threshold;
    int stop_threshold;
};

typedef struct
{
    struct pcm_config pcm_cfg;
    uint32_t frame_bytes;
    uint32_t period_bytes;
    uint32_t buffer_bytes;
    int open_count;
    int occupied_pid;
    int volume_percent;
    int applied_volume;
    bool configured;
    bool prepared;
    bool started;
    bool stop_pending;
    bool stopping;
    uint64_t stop_ticket;
    uint32_t xrun_count;
    int last_error;
    uint8_t *pcm_ring;
    uint32_t pcm_ring_bytes;
    uint32_t pcm_ring_rd;
    uint32_t pcm_ring_wr;
    uint32_t pcm_ring_used;
} snd_dev_t;

static snd_dev_t _snd = {.volume_percent = 100, .applied_volume = -1};
static pthread_mutex_t _snd_lock;
static pthread_t _snd_feeder_tid;
static vdevice_t *_snd_dev;

/* Set by snd_write when it returns VFS_ERR_RETRY (ring full) so the feeder
 * must re-issue vfs_wakeup even without new drain progress. */
static bool _snd_writer_parked = false;

/* Linear-interpolation resampler to the fixed 48 kHz DSP rate.  prev is the
 * last source frame of the previous chunk, rel is the 32.32 source position
 * of the next output frame relative to prev. */
static struct
{
    int16_t prev[2];
    bool primed;
    uint64_t rel;
    uint64_t step;
} _rs;
static int16_t _rs_out[SND_OUT_CAPACITY * 2];

static inline int snd_owner_pid(int pid)
{
    return proc_getpid_or_raw(pid);
}

static int snd_sample_bytes(int bit_depth)
{
    switch (bit_depth)
    {
    case 8:
    case -8:
        return 1;
    case 16:
        return 2;
    case 24:
        return 3;
    case 32:
        return 4;
    default:
        return -1;
    }
}

static bool snd_rate_supported(int rate)
{
    switch (rate)
    {
    case 8000:
    case 16000:
    case 32000:
    case 44100:
    case 48000:
    case 96000:
        return true;
    default:
        return false;
    }
}

/* ---- client-format PCM ring (same shape as the raspix soundd) ---- */

static void audio_pcm_ring_reset(void)
{
    _snd.pcm_ring_rd = 0;
    _snd.pcm_ring_wr = 0;
    _snd.pcm_ring_used = 0;
}

static uint32_t audio_pcm_ring_pending_bytes(void)
{
    return _snd.pcm_ring_used;
}

static uint32_t audio_pcm_ring_avail_bytes(void)
{
    if (_snd.pcm_ring_bytes <= _snd.pcm_ring_used)
        return 0;
    return _snd.pcm_ring_bytes - _snd.pcm_ring_used;
}

static uint32_t audio_pcm_ring_contig_read_bytes(void)
{
    if (_snd.pcm_ring == NULL || _snd.pcm_ring_used == 0)
        return 0;
    if (_snd.pcm_ring_rd < _snd.pcm_ring_wr)
        return _snd.pcm_ring_wr - _snd.pcm_ring_rd;
    return _snd.pcm_ring_bytes - _snd.pcm_ring_rd;
}

static uint32_t audio_pcm_ring_write_bytes(const uint8_t *src, uint32_t size)
{
    uint32_t first;

    if (size > audio_pcm_ring_avail_bytes())
        size = audio_pcm_ring_avail_bytes();
    if (size == 0)
        return 0;
    first = MIN(size, _snd.pcm_ring_bytes - _snd.pcm_ring_wr);
    memcpy(_snd.pcm_ring + _snd.pcm_ring_wr, src, first);
    if (size > first)
        memcpy(_snd.pcm_ring, src + first, size - first);
    _snd.pcm_ring_wr = (_snd.pcm_ring_wr + size) % _snd.pcm_ring_bytes;
    _snd.pcm_ring_used += size;
    return size;
}

static void audio_pcm_ring_consume_bytes(uint32_t size)
{
    if (size > _snd.pcm_ring_used)
        size = _snd.pcm_ring_used;
    _snd.pcm_ring_rd = (_snd.pcm_ring_rd + size) % _snd.pcm_ring_bytes;
    _snd.pcm_ring_used -= size;
}

static uint32_t audio_pcm_ring_capacity_bytes(uint32_t buffer_bytes, uint32_t frame_bytes)
{
    uint32_t ring_bytes = buffer_bytes * SND_RING_MULTIPLIER;

    if (ring_bytes < SND_RING_MIN_BYTES)
        ring_bytes = SND_RING_MIN_BYTES;
    if (ring_bytes > SND_RING_MAX_BYTES)
        ring_bytes = SND_RING_MAX_BYTES;
    if (frame_bytes != 0)
        ring_bytes = (ring_bytes / frame_bytes) * frame_bytes;
    if (ring_bytes < frame_bytes)
        ring_bytes = frame_bytes;
    return ring_bytes;
}

/* ---- format conversion to the fixed 48 kHz / S16_LE / stereo DSP graph ---- */

static void rs_reset(int rate)
{
    _rs.primed = false;
    _rs.rel = 0;
    _rs.prev[0] = _rs.prev[1] = 0;
    if (rate <= 0)
        rate = (int)GK_AUDIO_RATE;
    _rs.step = ((uint64_t)(uint32_t)rate << 32) / GK_AUDIO_RATE;
    if (_rs.step == 0)
        _rs.step = 1;
}

static int32_t snd_decode_sample(const uint8_t *s, int bit_depth)
{
    switch (bit_depth)
    {
    case 8:
        return (int32_t)(int8_t)s[0] * 256;
    case -8:
        return ((int32_t)s[0] - 128) * 256;
    case 16:
        return (int32_t)(int16_t)((uint16_t)s[0] | ((uint16_t)s[1] << 8));
    case 24:
    {
        int32_t v = (int32_t)((uint32_t)s[0] | ((uint32_t)s[1] << 8) |
                              ((uint32_t)s[2] << 16));
        if (v & 0x800000)
            v |= (int32_t)0xff000000;
        return v >> 8;
    }
    case 32:
    {
        int32_t v = (int32_t)((uint32_t)s[0] | ((uint32_t)s[1] << 8) |
                              ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24));
        return v >> 8;
    }
    default:
        return 0;
    }
}

static void snd_decode_frame(const uint8_t *raw, int16_t out[2])
{
    int bps = snd_sample_bytes(_snd.pcm_cfg.bit_depth);
    int32_t l = snd_decode_sample(raw, _snd.pcm_cfg.bit_depth);
    int32_t r = (_snd.pcm_cfg.channels >= 2 && bps > 0)
                    ? snd_decode_sample(raw + bps, _snd.pcm_cfg.bit_depth)
                    : l;

    out[0] = (int16_t)l;
    out[1] = (int16_t)r;
}

static void rs_push(const int16_t cur[2], uint32_t *out_frames)
{
    if (!_rs.primed)
    {
        _rs.prev[0] = cur[0];
        _rs.prev[1] = cur[1];
        _rs.primed = true;
        _rs.rel = 0;
        return;
    }
    while (_rs.rel < RS_ONE)
    {
        uint32_t frac = (uint32_t)_rs.rel;
        for (unsigned c = 0; c < 2; c++)
        {
            int32_t a = _rs.prev[c], b = cur[c];
            int32_t v = a + (int32_t)(((int64_t)(b - a) * frac) >> 32);
            _rs_out[*out_frames * 2 + c] = (int16_t)v;
        }
        (*out_frames)++;
        _rs.rel += _rs.step;
    }
    _rs.prev[0] = cur[0];
    _rs.prev[1] = cur[1];
    _rs.rel -= RS_ONE;
}

/* ---- stream lifecycle (front-end flags only; the feeder drives the DSP) ---- */

static void snd_request_stop(void)
{
    _snd.stop_pending = true;
}

static int snd_stop_and_release(bool reset_config)
{
    if (_snd.configured && _snd.started)
        snd_request_stop();

    audio_pcm_ring_reset();
    rs_reset(_snd.pcm_cfg.rate);
    _snd.prepared = false;
    _snd.started = false;
    _snd.stopping = false;
    _snd.stop_ticket = 0;
    if (reset_config)
    {
        _snd.configured = false;
        memset(&_snd.pcm_cfg, 0, sizeof(_snd.pcm_cfg));
        _snd.frame_bytes = 0;
        _snd.period_bytes = 0;
        _snd.buffer_bytes = 0;
        if (_snd.pcm_ring != NULL)
        {
            free(_snd.pcm_ring);
            _snd.pcm_ring = NULL;
        }
        _snd.pcm_ring_bytes = 0;
        audio_pcm_ring_reset();
    }
    return 0;
}

static int snd_hw_params(const struct pcm_config *cfg)
{
    int bps = snd_sample_bytes(cfg->bit_depth);
    uint32_t frame_size, period_bytes, buffer_bytes, ring_bytes;
    uint8_t *ring;

    if (bps < 0 || !snd_rate_supported(cfg->rate) ||
        cfg->channels < 1 || cfg->channels > 2 ||
        cfg->period_size <= 0 || cfg->period_count <= 0)
    {
        slog("8gen3-snd: unsupported format %dch/%dbit/%dHz\n",
             cfg->channels, cfg->bit_depth, cfg->rate);
        return -1;
    }

    frame_size = (uint32_t)(cfg->channels * bps);
    period_bytes = (uint32_t)cfg->period_size * frame_size;
    buffer_bytes = period_bytes * (uint32_t)cfg->period_count;
    if (frame_size == 0 || period_bytes == 0 || buffer_bytes == 0)
        return -1;

    snd_stop_and_release(true);

    ring_bytes = audio_pcm_ring_capacity_bytes(buffer_bytes, frame_size);
    ring = (uint8_t *)malloc(ring_bytes);
    if (ring == NULL)
        return -1;

    _snd.pcm_ring = ring;
    _snd.pcm_ring_bytes = ring_bytes;
    audio_pcm_ring_reset();
    memcpy(&_snd.pcm_cfg, cfg, sizeof(*cfg));
    _snd.frame_bytes = frame_size;
    _snd.period_bytes = period_bytes;
    _snd.buffer_bytes = buffer_bytes;
    _snd.configured = true;
    _snd.prepared = false;
    _snd.started = false;
    _snd.last_error = 0;
    rs_reset(cfg->rate);
    return 0;
}

static int snd_prepare_stream(void)
{
    if (!_snd.configured)
    {
        slog("8gen3-snd: snd_prepare_stream: stream not configured\n");
        return -1;
    }
    if (_snd.prepared)
        return 0;
    if (audio_backend_failed())
        return -1;

    /* Stop first (the feeder issues it) so the DSP completes every pending
     * period, then reclaim the ring - same order as the reference driver. */
    snd_request_stop();
    _snd.started = false;
    audio_pcm_ring_reset();
    rs_reset(_snd.pcm_cfg.rate);
    _snd.prepared = true;
    return 0;
}

static int snd_start_stream(void)
{
    if (!_snd.prepared)
        return -1;
    if (_snd.started)
        return 0;
    if (audio_backend_failed())
        return -1;
    _snd.started = true;
    return 0;
}

/* ---- feeder: the only owner of the backend ---- */

static bool sound_feed_locked(void)
{
    bool consumed = false;
    uint32_t frame_bytes = _snd.frame_bytes;

    if (!_snd.started || _snd.stopping || _snd.stop_pending ||
        _snd.pcm_ring == NULL || frame_bytes == 0 || !audio_backend_ready())
        return false;

    /* Fast path: the client already speaks the DSP format, so contiguous
     * ring bytes go straight into a DMA period. */
    if (_snd.pcm_cfg.rate == (int)GK_AUDIO_RATE && _snd.pcm_cfg.bit_depth == 16 &&
        _snd.pcm_cfg.channels == (int)GK_AUDIO_CHANNELS)
    {
        while (audio_backend_can_write() && audio_pcm_ring_pending_bytes() >= frame_bytes)
        {
            uint32_t chunk = audio_pcm_ring_contig_read_bytes();
            uint64_t written;

            chunk = (chunk / frame_bytes) * frame_bytes;
            if (chunk > GK_AUDIO_PERIOD_BYTES)
                chunk = GK_AUDIO_PERIOD_BYTES;
            if (chunk == 0)
                break;
            written = audio_backend_write(_snd.pcm_ring + _snd.pcm_ring_rd, chunk);
            if (written == 0)
                break;
            audio_pcm_ring_consume_bytes((uint32_t)written);
            consumed = true;
        }
        return consumed;
    }

    while (audio_backend_can_write() && audio_pcm_ring_pending_bytes() >= frame_bytes)
    {
        uint32_t out_frames = 0;
        uint32_t in_frames = 0;
        uint64_t written;

        while (out_frames < SND_OUT_FRAMES && audio_pcm_ring_pending_bytes() >= frame_bytes)
        {
            uint8_t raw[8];
            int16_t cur[2];
            uint32_t rd = _snd.pcm_ring_rd;

            for (uint32_t i = 0; i < frame_bytes; i++)
                raw[i] = _snd.pcm_ring[(rd + i) % _snd.pcm_ring_bytes];
            snd_decode_frame(raw, cur);
            audio_pcm_ring_consume_bytes(frame_bytes);
            in_frames++;
            rs_push(cur, &out_frames);
        }
        if (out_frames == 0)
        {
            if (in_frames == 0)
                break;
            continue;
        }
        written = audio_backend_write(_rs_out, (uint64_t)out_frames * 4U);
        if (written == 0)
            break;
        consumed = true;
    }
    return consumed;
}

static void *sound_feeder_thread(void *arg)
{
    uint32_t idle_us = SND_FEED_IDLE_US;

    UNUSED(arg);
    while (true)
    {
        bool wake_writer = false;
        bool consumed;
        uint32_t sleep_us;

        /* Backend state is feeder-exclusive, so it is advanced outside the
         * front-end lock: bring-up can take seconds and must never block an
         * IPC handler. */
        audio_backend_poll();

        pthread_mutex_lock(&_snd_lock);
        if (_snd.stop_pending)
        {
            uint64_t ticket;

            _snd.stop_pending = false;
            ticket = audio_backend_stop();
            if (ticket != 0)
            {
                _snd.stop_ticket = ticket;
                _snd.stopping = true;
            }
        }
        if (_snd.stopping)
        {
            uint64_t state = audio_backend_stop_state(_snd.stop_ticket);

            if (state != 0)
            {
                _snd.stopping = false;
                _snd.stop_ticket = 0;
            }
        }
        if (audio_backend_failed() && _snd.configured && _snd.started)
        {
            _snd.prepared = false;
            _snd.started = false;
            _snd.xrun_count++;
            _snd.last_error = -1;
            wake_writer = true;
        }
        if (_snd.configured && _snd.volume_percent != _snd.applied_volume &&
            audio_backend_ready())
        {
            if (audio_backend_volume((uint64_t)_snd.volume_percent) != 0)
                _snd.applied_volume = _snd.volume_percent;
        }

        consumed = sound_feed_locked();
        if (consumed)
            wake_writer = true;

        /* A parked writer sleeps in vfsd and depends on us for the wakeup.
         * Re-issue it as soon as the ring has room, or when the stream left
         * the running state so the retry can fail fast instead of hanging. */
        if (_snd_writer_parked &&
            (!_snd.started || audio_backend_failed() ||
             (_snd.frame_bytes != 0 &&
              audio_pcm_ring_avail_bytes() >= _snd.frame_bytes)))
            wake_writer = true;
        if (wake_writer)
            _snd_writer_parked = false;

        if (consumed || wake_writer || audio_pcm_ring_pending_bytes() != 0)
        {
            idle_us = SND_FEED_IDLE_US;
            sleep_us = SND_FEED_IDLE_US;
        }
        else
        {
            if (idle_us < SND_FEED_DEEP_IDLE_US)
                idle_us += SND_FEED_IDLE_US;
            sleep_us = idle_us;
        }
        pthread_mutex_unlock(&_snd_lock);

        if (wake_writer && _snd_dev != NULL)
            vfs_wakeup(_snd_dev->mnt_info.node, VFS_EVT_WR);
        usleep(sleep_us);
    }
    return NULL;
}

/* ---- vdevice handlers (qemu snd contract) ---- */

static int snd_open(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info, int oflag, void *p)
{
    UNUSED(dev);
    UNUSED(fd);
    UNUSED(info);
    UNUSED(oflag);
    UNUSED(p);

    from_pid = snd_owner_pid(from_pid);
    pthread_mutex_lock(&_snd_lock);
    snd_stop_and_release(true);
    _snd.open_count = 1;
    _snd.occupied_pid = from_pid;
    pthread_mutex_unlock(&_snd_lock);
    return 0;
}

static int snd_close(vdevice_t *dev, int fd, int from_pid, uint32_t node, fsinfo_t *info, void *p)
{
    UNUSED(dev);
    UNUSED(fd);
    UNUSED(node);
    UNUSED(info);
    UNUSED(p);

    from_pid = snd_owner_pid(from_pid);
    pthread_mutex_lock(&_snd_lock);
    if (_snd.occupied_pid != from_pid)
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }
    _snd.open_count = 0;
    snd_stop_and_release(true);
    pthread_mutex_unlock(&_snd_lock);
    return 0;
}

static int snd_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
                     const void *buf, int size, off_t offset, void *p)
{
    const uint8_t *src;
    int total = 0;

    UNUSED(dev);
    UNUSED(fd);
    UNUSED(info);
    UNUSED(offset);
    UNUSED(p);

    from_pid = snd_owner_pid(from_pid);
    if (size <= 0)
        return -1;

    pthread_mutex_lock(&_snd_lock);
    if (!_snd.configured || _snd.occupied_pid != from_pid || audio_backend_failed())
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }
    if (!_snd.prepared && snd_prepare_stream() != 0)
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }
    if (!_snd.started && snd_start_stream() != 0)
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }
    if (_snd.frame_bytes == 0)
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }
    pthread_mutex_unlock(&_snd_lock);

    size = (size / (int)_snd.frame_bytes) * (int)_snd.frame_bytes;
    if (size == 0)
        return 0;

    src = (const uint8_t *)buf;
    while (total < size)
    {
        uint32_t consumed;

        pthread_mutex_lock(&_snd_lock);
        consumed = (uint32_t)(size - total);
        if (audio_pcm_ring_avail_bytes() < consumed)
            consumed = audio_pcm_ring_avail_bytes();
        consumed = (consumed / _snd.frame_bytes) * _snd.frame_bytes;
        if (consumed != 0)
        {
            consumed = audio_pcm_ring_write_bytes(src + total, consumed);
            total += (int)consumed;
            pthread_mutex_unlock(&_snd_lock);
            continue;
        }
        pthread_mutex_unlock(&_snd_lock);
        break;
    }

    /* Never sleep here: this runs in IPC handler context where usleep()
     * degenerates to a yield-spin.  When the ring is full, hand the waiting
     * over to vfsd: return VFS_ERR_RETRY so the client libc blocks on
     * VFS_EVT_WR and the feeder thread wakes it after drain. */
    if (total == 0)
    {
        _snd_writer_parked = true;
        return VFS_ERR_RETRY;
    }
    return total;
}

static int snd_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
                    void *buf, int size, off_t offset, void *p)
{
    UNUSED(dev);
    UNUSED(fd);
    UNUSED(from_pid);
    UNUSED(info);
    UNUSED(buf);
    UNUSED(size);
    UNUSED(offset);
    UNUSED(p);

    /* No capture path on this board: the WSA883x amps are output-only, so
     * there is no input stream to configure - exactly like the reference
     * device when it reports zero input streams. */
    return -1;
}

static uint32_t snd_check_poll_events(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info, void *p)
{
    uint32_t events = 0;

    UNUSED(fd);
    UNUSED(from_pid);
    UNUSED(info);
    UNUSED(p);

    pthread_mutex_lock(&_snd_lock);
    UNUSED(dev);
    if (_snd.configured && _snd.frame_bytes != 0 &&
        audio_pcm_ring_avail_bytes() >= _snd.frame_bytes)
        events = VFS_EVT_WR;
    pthread_mutex_unlock(&_snd_lock);
    return events;
}

static int snd_dcntl(vdevice_t *dev, int from_pid, int cmd, proto_t *in, proto_t *ret, void *p)
{
    int result = 0;
    struct pcm_config cfg;

    UNUSED(dev);
    UNUSED(p);

    pthread_mutex_lock(&_snd_lock);
    if (_snd.occupied_pid != snd_owner_pid(from_pid))
    {
        pthread_mutex_unlock(&_snd_lock);
        return -1;
    }

    switch (cmd)
    {
    case CTRL_PCM_DEV_HW:
        memset(&cfg, 0, sizeof(cfg));
        proto_read_to(in, &cfg, sizeof(cfg));
        result = snd_hw_params(&cfg);
        break;
    case CTRL_PCM_DEV_HW_FREE:
        result = snd_stop_and_release(true);
        break;
    case CTRL_PCM_DEV_PRPARE:
        result = snd_prepare_stream();
        break;
    case CTRL_PCM_BUF_AVAIL:
        if (!_snd.configured || _snd.buffer_bytes == 0)
            result = -1;
        else
            result = (int)MIN(_snd.buffer_bytes, audio_pcm_ring_avail_bytes());
        break;
    case CTRL_PCM_DEV_HW_IN:
        memset(&cfg, 0, sizeof(cfg));
        proto_read_to(in, &cfg, sizeof(cfg));
        slog("8gen3-snd: no input stream for %dch/%dbit/%dHz\n",
             cfg.channels, cfg.bit_depth, cfg.rate);
        result = -1;
        break;
    case CTRL_PCM_DEV_HW_FREE_IN:
        result = 0;
        break;
    case CTRL_PCM_DEV_PRPARE_IN:
        result = -1;
        break;
    case CTRL_PCM_BUF_AVAIL_IN:
        result = 0;
        break;
    case CTRL_PCM_DEV_START_IN:
        result = -1;
        break;
    case CTRL_SND_SET_VOLUME:
        result = proto_read_int(in);
        if (result >= 0 && result <= 100)
        {
            _snd.volume_percent = result;
            result = 0;
        }
        else
        {
            result = -1;
        }
        break;
    case CTRL_SND_GET_VOLUME:
        result = _snd.volume_percent;
        break;
    case CTRL_SND_GET_STATS:
        /* {xrun_count, last_error} packed as two ints, same as the reference. */
        PF->addi(ret, (int)_snd.xrun_count);
        PF->addi(ret, _snd.last_error);
        pthread_mutex_unlock(&_snd_lock);
        return 0;
    default:
        result = -1;
        break;
    }

    pthread_mutex_unlock(&_snd_lock);
    PF->addi(ret, result);
    return 0;
}

static int snd_loop_step(vdevice_t *dev, void *p)
{
    static uint32_t idle_ms = 5;

    UNUSED(p);

    /* The feeder thread pumps the DSP and the wakeups; this only keeps the
     * reference driver's adaptive idle ramp (busy 5 ms, idle 5 -> 50 ms). */
    pthread_mutex_lock(&_snd_lock);
    bool busy = _snd.configured && _snd.frame_bytes != 0 &&
                audio_pcm_ring_avail_bytes() >= _snd.frame_bytes;
    if (busy && _snd_dev != NULL)
        vfs_wakeup(dev->mnt_info.node, VFS_EVT_WR);
    pthread_mutex_unlock(&_snd_lock);

    if (busy)
        idle_ms = 5;
    else if (idle_ms < 50)
        idle_ms += 5;
    usleep(idle_ms * 1000);
    return 0;
}

int main(int argc, char **argv)
{
    const char *mnt_point = argc > 1 ? argv[1] : "/dev/sound0";
    vdevice_t dev;

    pthread_mutex_init(&_snd_lock, NULL);
    if (audio_backend_init() != 0)
        slog("8gen3-snd: backend unavailable; PCM requests will fail\n");

    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "qcom8gen3-snd");
    dev.open = snd_open;
    dev.close = snd_close;
    dev.read = snd_read;
    dev.write = snd_write;
    dev.dev_cntl = snd_dcntl;
    dev.loop_step = snd_loop_step;
    dev.check_poll_events = snd_check_poll_events;
    _snd_dev = &dev;

    if (pthread_create(&_snd_feeder_tid, NULL, sound_feeder_thread, NULL) != 0)
    {
        slog("8gen3-snd: pthread_create failed\n");
        return 1;
    }

    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}