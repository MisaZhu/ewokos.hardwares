#include <bsp/bsp_sd.h>
#include <stdlib.h>
#include <stdint.h>
#include <sysinfo.h>
#include <string.h>
#include <pthread.h>
#include <ewoksys/syscall.h>
#include <sd/sd.h>
#include <ewoksys/mmio.h>
#include <arch/bcm2712/mmc.h>
#include <arch/bcm2712/mmio.h>

static void* cache_entry[4096] = {0};
static uint8_t* prefetch_buf = 0;
static uint32_t prefetch_buf_sectors = 0;
static int _sd_aggressive_read_opt = 1;

#define SD_CACHE_PAGE_SECTORS 8U
#define SD_CACHE_PAGE_SIZE (SD_CACHE_PAGE_SECTORS * 512U)
/*
 * Bounded page cache: the table used to allocate pages on demand and never
 * free them, so the daemon heap grew without limit (hundreds of MB on the
 * raspi5 SD path). Cap the resident pages (16MB) and keep them in a simple
 * LRU list; the least recently used page is evicted before a new one is
 * allocated. Hot metadata pages are re-touched constantly and survive.
 */
#define SD_CACHE_MAX_PAGES 4096U

/*
 * Keep prefetch batches small (8 pages = 64 sectors = one 32KB
 * CMD18). Larger batches make every cold read hold the card for
 * longer, widening the window for card stalls mid-transfer and
 * delaying any following command. Small batches stay responsive
 * while still amortizing misses for sequential access.
 */
#define SD_CACHE_MAX_BATCH_PAGES 8U
/* Streaming (cache-bypass) runs land straight in the caller's buffer
 * and are issued only for bulk sequential reads, where per-command
 * overhead (CMD18 + manual CMD12 + busy poll) dominates. Let them
 * ride the full vfs transfer chunk (SHM_MAX, 256KB = 64 pages) in one
 * CMD18; mmc_read_blocks' CMD12/reinit recovery bounds the stall risk. */
#define SD_STREAM_MAX_BATCH_PAGES 64U

typedef struct sd_cache_page {
    struct sd_cache_page* prev;   /* more recent */
    struct sd_cache_page* next;   /* less recent */
    uint32_t page;
    uint8_t  data[SD_CACHE_PAGE_SIZE];
} sd_cache_page_t;

static sd_cache_page_t* _lru_head = NULL;
static sd_cache_page_t* _lru_tail = NULL;
static uint32_t _cache_pages = 0;
static pthread_mutex_t _sd_cache_lock = PTHREAD_MUTEX_INITIALIZER;

static void bsp_sd_lru_unlink(sd_cache_page_t* n) {
    if(n->prev != NULL)
        n->prev->next = n->next;
    else
        _lru_head = n->next;
    if(n->next != NULL)
        n->next->prev = n->prev;
    else
        _lru_tail = n->prev;
    n->prev = NULL;
    n->next = NULL;
}

static void bsp_sd_lru_push_head(sd_cache_page_t* n) {
    n->prev = NULL;
    n->next = _lru_head;
    if(_lru_head != NULL)
        _lru_head->prev = n;
    else
        _lru_tail = n;
    _lru_head = n;
}

static void bsp_sd_lru_touch(sd_cache_page_t* n) {
    if(n == _lru_head)
        return;
    bsp_sd_lru_unlink(n);
    bsp_sd_lru_push_head(n);
}

static void** bsp_sd_get_l3(uint32_t sector, int create) {
    uint32_t l1 = (sector >> 21) & 0x1FF;
    if(cache_entry[l1] == 0 && create)
        cache_entry[l1] = calloc(4096, 1);
    if(cache_entry[l1] == 0)
        return 0;

    void **l2_entry = cache_entry[l1];
    uint32_t l2 = (sector >> 12) & 0x1FF;
    if(l2_entry[l2] == 0 && create)
        l2_entry[l2] = calloc(4096, 1);
    if(l2_entry[l2] == 0)
        return 0;

    return l2_entry[l2];
}

/* Caller holds _sd_cache_lock. */
static void bsp_sd_cache_remove(sd_cache_page_t* n) {
    if(n == NULL)
        return;
    void** l3_entry = bsp_sd_get_l3(n->page * SD_CACHE_PAGE_SECTORS, 0);
    if(l3_entry != NULL) {
        uint32_t l3 = n->page & 0x1FF;
        if(l3_entry[l3] == (void*)n)
            l3_entry[l3] = 0;
    }
    bsp_sd_lru_unlink(n);
    if(_cache_pages > 0)
        _cache_pages--;
    free(n);
}

/* Caller holds _sd_cache_lock. */
static void bsp_sd_cache_evict_one(void) {
    if(_lru_tail != NULL)
        bsp_sd_cache_remove(_lru_tail);
}

static int bsp_sd_ensure_prefetch_buf(uint32_t sectors) {
    if(sectors <= prefetch_buf_sectors)
        return 0;
    uint8_t* new_buf = realloc(prefetch_buf, sectors * 512U);
    if(new_buf == 0)
        return -1;
    prefetch_buf = new_buf;
    prefetch_buf_sectors = sectors;
    return 0;
}

static int32_t bsp_sd_fill_page_cache(uint32_t start_page, uint32_t page_count) {
    uint32_t start_sector = start_page * SD_CACHE_PAGE_SECTORS;
    uint32_t sectors = page_count * SD_CACHE_PAGE_SECTORS;

    if(page_count == 0)
        return 0;
    if(bsp_sd_ensure_prefetch_buf(sectors) != 0)
        return -1;
    if(mmc_read_blocks(prefetch_buf, start_sector, sectors) != (int32_t)sectors)
        return -1;

    for(uint32_t i = 0; i < page_count; i++) {
        uint32_t page = start_page + i;
        void **l3_entry = bsp_sd_get_l3(page * SD_CACHE_PAGE_SECTORS, 1);
        uint32_t l3 = page & 0x1FF;
        if(l3_entry == 0)
            return -1;
        sd_cache_page_t* page_node = (sd_cache_page_t*)l3_entry[l3];
        if(page_node == 0) {
            if(_cache_pages >= SD_CACHE_MAX_PAGES)
                bsp_sd_cache_evict_one();
            page_node = (sd_cache_page_t*)malloc(sizeof(sd_cache_page_t));
            if(page_node == 0)
                return -1;
            page_node->page = page;
            l3_entry[l3] = page_node;
            bsp_sd_lru_push_head(page_node);
            _cache_pages++;
        }
        else {
            bsp_sd_lru_touch(page_node);
        }
        memcpy(page_node->data, prefetch_buf + i * SD_CACHE_PAGE_SIZE, SD_CACHE_PAGE_SIZE);
    }
    return 0;
}

static int32_t bsp_sd_read_cache_sectors(int32_t sector, void *buf, uint32_t count) {
    uint8_t *out = (uint8_t*)buf;
    uint32_t current_sector = (uint32_t)sector;
    uint32_t remaining = count;

    pthread_mutex_lock(&_sd_cache_lock);
    while(remaining > 0) {
        uint32_t page = current_sector >> 3;
        uint32_t sector_offset = current_sector & (SD_CACHE_PAGE_SECTORS - 1);
        void **l3_entry = bsp_sd_get_l3(current_sector, 1);
        uint32_t l3 = page & 0x1FF;
        if(l3_entry == 0) {
            pthread_mutex_unlock(&_sd_cache_lock);
            return -1;
        }

        if(l3_entry[l3] == 0) {
            /*
             * Streaming path: a run of full, uncached pages is read
             * straight into the caller's buffer, skipping the
             * prefetch_buf->page->out double copy and keeping bulk data
             * out of the cache (it is never re-read, but would evict
             * hot metadata pages). Run length stays capped by
             * SD_CACHE_MAX_BATCH_PAGES to keep the card-stall window
             * small, same as the prefetch fills.
             */
            if(sector_offset == 0) {
                uint32_t max_run = 0x200 - l3;
                uint32_t run = remaining / SD_CACHE_PAGE_SECTORS;
                if(run > max_run)
                    run = max_run;
                if(run > SD_STREAM_MAX_BATCH_PAGES)
                    run = SD_STREAM_MAX_BATCH_PAGES;
                uint32_t uncached = 0;
                while(uncached < run && l3_entry[l3 + uncached] == 0)
                    uncached++;
                if(uncached >= 4) {
                    uint32_t run_sectors = uncached * SD_CACHE_PAGE_SECTORS;
                    if(mmc_read_blocks(out, current_sector, run_sectors) != (int32_t)run_sectors) {
                        pthread_mutex_unlock(&_sd_cache_lock);
                        return -1;
                    }
                    out += uncached * SD_CACHE_PAGE_SIZE;
                    current_sector += run_sectors;
                    remaining -= run_sectors;
                    continue;
                }
            }
            uint32_t needed_pages = (sector_offset + remaining + SD_CACHE_PAGE_SECTORS - 1) / SD_CACHE_PAGE_SECTORS;
            uint32_t max_pages = 0x200 - l3;
            if(needed_pages > max_pages)
                needed_pages = max_pages;
            if(needed_pages > SD_CACHE_MAX_BATCH_PAGES)
                needed_pages = SD_CACHE_MAX_BATCH_PAGES;
            if(bsp_sd_fill_page_cache(page, needed_pages) != 0) {
                pthread_mutex_unlock(&_sd_cache_lock);
                return -1;
            }
            /* The fill may have evicted this very slot when the cache is
             * full; refetch before reading it. */
            l3_entry = bsp_sd_get_l3(current_sector, 0);
            if(l3_entry == 0 || l3_entry[l3] == 0) {
                pthread_mutex_unlock(&_sd_cache_lock);
                return -1;
            }
        }

        sd_cache_page_t* page_node = (sd_cache_page_t*)l3_entry[l3];
        bsp_sd_lru_touch(page_node);
        uint8_t *page_buf = page_node->data;
        uint32_t sectors_to_copy = SD_CACHE_PAGE_SECTORS - sector_offset;
        if(sectors_to_copy > remaining)
            sectors_to_copy = remaining;
        memcpy(out, page_buf + sector_offset * 512U, sectors_to_copy * 512U);
        out += sectors_to_copy * 512U;
        current_sector += sectors_to_copy;
        remaining -= sectors_to_copy;
    }
    pthread_mutex_unlock(&_sd_cache_lock);
    return 0;
}

static int32_t bsp_sd_read_cache(int32_t sector, void *buf) {
    return bsp_sd_read_cache_sectors(sector, buf, 1);
}

/* Drop the cached pages covering [sector, sector+count). Needed after a
 * failed/partial card write: the card may have programmed a prefix of
 * the range while the cache still holds the old data, so those pages
 * must be re-fetched from the card on the next read instead of serving
 * stale bytes. Caller holds _sd_cache_lock. */
static void bsp_sd_invalidate_sectors(uint32_t sector, uint32_t count) {
    for(uint32_t i = 0; i < count; i++) {
        void **l3_entry = bsp_sd_get_l3(sector + i, 0);
        if(l3_entry == 0)
            continue;
        uint32_t l3 = ((sector + i) >> 3) & 0x1FF;
        sd_cache_page_t* page_node = (sd_cache_page_t*)l3_entry[l3];
        if(page_node != 0)
            bsp_sd_cache_remove(page_node);
    }
}

static int32_t bsp_sd_write_cache(int32_t sector, const void *buf) {
    pthread_mutex_lock(&_sd_cache_lock);
    if(mmc_write_blocks(sector, 1, (void*)buf) != 1) {
        bsp_sd_invalidate_sectors((uint32_t)sector, 1);
        pthread_mutex_unlock(&_sd_cache_lock);
        return -1;
    }

    void **l3_entry = bsp_sd_get_l3(sector, 0);
    if(l3_entry != 0) {
        sd_cache_page_t* page_node = (sd_cache_page_t*)l3_entry[(sector >> 3) & 0x1FF];
        if(page_node != 0) {
            memcpy(page_node->data + (sector & (SD_CACHE_PAGE_SECTORS - 1)) * 512, (const void*)buf, 512);
            bsp_sd_lru_touch(page_node);
        }
    }
    pthread_mutex_unlock(&_sd_cache_lock);
    return 0;
}

static int32_t bsp_sd_write_cache_sectors(int32_t sector, const void *buf, uint32_t count) {
        const uint8_t *src = (const uint8_t*)buf;

        if(count == 0)
                return 0;
        pthread_mutex_lock(&_sd_cache_lock);
        if(mmc_write_blocks(sector, count, (void*)buf) != count) {
                bsp_sd_invalidate_sectors((uint32_t)sector, count);
                pthread_mutex_unlock(&_sd_cache_lock);
                return -1;
        }

        for(uint32_t i = 0; i < count; i++) {
                void **l3_entry = bsp_sd_get_l3((uint32_t)sector + i, 0);
                if(l3_entry != 0) {
                        uint32_t current_sector = (uint32_t)sector + i;
                        sd_cache_page_t* page_node = (sd_cache_page_t*)l3_entry[(current_sector >> 3) & 0x1FF];
                        if(page_node != 0) {
                                memcpy(page_node->data + (current_sector & (SD_CACHE_PAGE_SECTORS - 1)) * 512U,
                                                src + i * 512U, 512U);
                                bsp_sd_lru_touch(page_node);
                        }
                }
        }
        pthread_mutex_unlock(&_sd_cache_lock);
        return 0;
}

int32_t bsp_sd_init_by_info(void) {
    sys_info_t sysinfo;
    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo);
    _mmio_base = sysinfo.mmio.v_base;
    syscall3(SYS_MEM_MAP,
            (ewokos_addr_t)sysinfo.mmio.v_base,
            (ewokos_addr_t)sysinfo.mmio.phy_base,
            (ewokos_addr_t)sysinfo.mmio.size);
    syscall3(SYS_MEM_MAP,
            _mmio_base + PI5_EMMC_WIN_OFF,
            PI5_EMMC_PHY_WIN,
            PI5_EMMC_WIN_SIZE);
    syscall3(SYS_MEM_MAP,
            _mmio_base + PI5_RP1_WIN_OFF,
            PI5_RP1_PHY,
            PI5_RP1_WIN_SIZE);
    if(strstr(sysinfo.machine, "pi4") ||
            strstr(sysinfo.machine, "cm4") ||
            strstr(sysinfo.machine, "pi5")) {
        _sd_aggressive_read_opt = 0;
        return mmc_init(1);
    }
    _sd_aggressive_read_opt = 1;
    return mmc_init(0);
}

int bsp_sd_init(void) {
        int ret = sd_init_ex(bsp_sd_init_by_info, bsp_sd_read_cache,
                        bsp_sd_read_cache_sectors, bsp_sd_write_cache, bsp_sd_write_cache_sectors, bsp_sd_flush);
    if(ret == 0)
        sd_enable_sector_buffer(0);
    return ret;
}
