/* SPDX-License-Identifier: GPL-2.0-or-later */


#include "adt.h"
#include "afk.h"
#include "dcp.h"
#include "firmware.h"
#include "kboot.h"
#include "malloc.h"
#include "pmgr.h"
#include "dpxbar.h"
#include "rtkit.h"
#include "smc.h"
#include "soc.h"
#include <string.h>
#include "utils.h"

#include "dcp/dptx_phy.h"
#include "dcp/dcp_audio.h"

struct adt_function_smc_gpio {
    u32 phandle;
    char four_cc[4];
    u32 gpio;
    u32 unk;
};

static char dcp_pmgr_dev[16] = "DISP0_CPU0";
static u32 dcp_die;

static int dcp_dart_prot_slice(const char* path) {
    if (!path)
        return -1;
    int node = adt_path_offset(adt, path);
    u32 slice = 0;
    if (node >= 0 && ADT_GETPROP(adt, node, "clock-protection-slice-index", &slice) >= 0)
        return (int)slice;
    /* J604 fallback if the live ADT omits the property. */
    static const struct { const char* path; u32 slice; } map[] = {
        { "/arm-io/dart-dcp", 42 }, { "/arm-io/dart-disp0", 8 },
        { "/arm-io/dart-dcpext0", 5 }, { "/arm-io/dart-dispext0", 4 },
        { "/arm-io/dart-dcpext1", 30 }, { "/arm-io/dart-dispext1", 29 },
    };
    for (unsigned i = 0; i < ARRAY_SIZE(map); i++)
        if (!strcmp(map[i].path, path))
            return (int)map[i].slice;
    return -1;
}

static int dcp_m4_hdmi_power(const display_config_t *cfg)
{
    kboot_set_chosen("asahi,display-progress", "hdmi-gpio-validate");
    int node = adt_path_offset(adt, cfg->dp2hdmi_gpio);
    struct adt_function_smc_gpio dp2hdmi_pwr, hdmi_pwr;
    int smc_path[8];
    if (node < 0 ||
        !adt_getprop_exact(adt, node, "function-dp2hdmi_pwr_en", &dp2hdmi_pwr,
                           sizeof(dp2hdmi_pwr)) ||
        !adt_getprop_exact(adt, node, "function-hdmi_pwr_en", &hdmi_pwr, sizeof(hdmi_pwr)) ||
        !dp2hdmi_pwr.gpio || !hdmi_pwr.gpio || dp2hdmi_pwr.gpio == hdmi_pwr.gpio ||
        !dp2hdmi_pwr.phandle || dp2hdmi_pwr.phandle != hdmi_pwr.phandle ||
        adt_find_phandle_path(adt, "/arm-io/smc", dp2hdmi_pwr.phandle, smc_path,
                              ARRAY_SIZE(smc_path), NULL, 0) < 0) {
        printf("dcp: invalid M4 HDMI SMC GPIO functions\n");
        kboot_set_chosen("asahi,iboot-interface-result", "hdmi-gpio: invalid ADT functions");
        return -1;
    }

    kboot_set_chosen("asahi,display-progress", "hdmi-smc-init");
    smc_dev_t *smc = smc_init();
    if (!smc) {
        kboot_set_chosen("asahi,iboot-interface-result", "hdmi-gpio: SMC init failed");
        return -1;
    }

    kboot_set_chosen("asahi,display-progress", "hdmi-gpio-power");
    int hdmi_ret = smc_write_u32(smc, hdmi_pwr.gpio, BIT(24) | 1);
    int dp2hdmi_ret = hdmi_ret == 0 ? smc_write_u32(smc, dp2hdmi_pwr.gpio, BIT(24) | 1) : -1;
    smc_release(smc);
    char result[80];
    snprintf(result, sizeof(result), "hdmi-gpio: dp2hdmi=%d hdmi=%d", dp2hdmi_ret, hdmi_ret);
    kboot_set_chosen("asahi,iboot-interface-result", result);
    if (dp2hdmi_ret != 0 || hdmi_ret != 0) {
        printf("dcp: %s\n", result);
        return -1;
    }
    mdelay(100);
    return 0;
}

static int dcp_hdmi_dptx_init(dcp_dev_t *dcp, const display_config_t *cfg)
{
    dcp->die = cfg->die;
    if (!dcp->phy) {
        if (cfg->dp2hdmi_gpio[0]) {
            int node = adt_path_offset(adt, cfg->dp2hdmi_gpio);
            if (node < 0) {
                printf("dcp: failed to find dp2hdmi-gpio node '%s'\n", cfg->dp2hdmi_gpio);
                return -1;
            }
            struct adt_function_smc_gpio dp2hdmi_pwr, hdmi_pwr;

            int err = adt_getprop_copy(adt, node, "function-dp2hdmi_pwr_en", &dp2hdmi_pwr,
                                       sizeof(dp2hdmi_pwr));
            if (err < 0)
                printf("dcp: failed to get dp2hdmi_pwr_en gpio\n");
            else
                dcp->dp2hdmi_pwr_gpio = dp2hdmi_pwr.gpio;
            err = adt_getprop_copy(adt, node, "function-hdmi_pwr_en", &hdmi_pwr, sizeof(hdmi_pwr));
            if (err < 0)
                printf("dcp: failed to get hdmi_pwr_en gpio\n");
            else
                dcp->hdmi_pwr_gpio = hdmi_pwr.gpio;

            if (dcp->dp2hdmi_pwr_gpio && dcp->hdmi_pwr_gpio) {
                smc_dev_t *smc = smc_init();
                if (smc) {
                    smc_write_u32(smc, dcp->dp2hdmi_pwr_gpio, 0x800001);
                    smc_write_u32(smc, dcp->hdmi_pwr_gpio, 0x800001);
                    smc_shutdown(smc);
                }
            }
        }

        dcp->phy = dptx_phy_init(cfg->dptx_phy, cfg->dcp_index);
        if (!dcp->phy) {
            printf("dcp: failed to init (lp)dptx-phy '%s'\n", cfg->dptx_phy);
            return -1;
        }
    }

    dcp->dpav_ep = dcp_dpav_init(dcp);
    if (!dcp->dpav_ep) {
        printf("dcp: failed to initialize dpav endpoint\n");
        return -1;
    }

    dcp->dptx_ep = dcp_dptx_init(dcp, cfg->num_dptxports);
    if (!dcp->dptx_ep) {
        printf("dcp: failed to initialize dptx-port endpoint\n");
        dcp_dpav_shutdown(dcp->dpav_ep);
        return -1;
    }

#ifdef RTKIT_SYSLOG
    // start system endpoint when extended logging is requested
    dcp->system_ep = dcp_system_init(dcp);
    if (!dcp->system_ep) {
        printf("dcp: failed to initialize system endpoint\n");
        dcp_dptx_shutdown(dcp->dptx_ep);
        dcp_dpav_shutdown(dcp->dpav_ep);
        return -1;
    }

    dcp_system_set_property_u64(dcp->system_ep, "gAFKConfigLogMask", 0xffff);
#endif

    return 0;
}

int dcp_connect_dptx(dcp_dev_t *dcp)
{
    if (dcp->dptx_ep && dcp->phy) {
        kboot_set_chosen("asahi,display-progress", "hdmi-link");
        /* Linux dcp_typec_phy_on(): power/configure the DP PHY before DCP
         * connect/request_display so AUX is live when firmware probes. */
        if (dptx_phy_is_atc(dcp->phy)) {
            int pr = dptx_phy_activate(dcp->phy);
            printf("dcp: pre-activate ATC DP PHY ret=%d\n", pr);
        }
        int ret = dcp_dptx_connect(dcp->dptx_ep, dcp->phy, dcp->die, 0);
        if (ret < 0)
            return ret;
        kboot_set_chosen("asahi,display-progress", "hdmi-controller-open");
        if (dcp->dpav_ep)
            return dcp_dpav_open(dcp->dpav_ep);
    }

    return 0;
}

int dcp_set_hpd(dcp_dev_t *dcp, bool hpd)
{
    if (!dcp || !dcp->dptx_ep || !dcp->phy)
        return -1;
    return dcp_dptx_hpd(dcp->dptx_ep, 0, hpd);
}

int dcp_work(dcp_dev_t *dcp)
{
    return afk_epic_work(dcp->afk, -1);
}

static int dcp_create_firmware_mappings(const display_config_t *cfg, dcp_dev_t *dcp)
{
    int created = 0;
    int dcp_node = adt_path_offset(adt, cfg->dcp);
    int node = adt_first_child_offset(adt, dcp_node);
    if (node < 0) {
        printf("dcp: iop-dcp*-nub not found!\n");
        return -1;
    }

    u64 asc_dram_mask;
    if (ADT_GETPROP(adt, node, "asc-dram-mask", &asc_dram_mask) < 0)
        asc_dram_mask = 0;

    const struct adt_segment_ranges *seg;
    u32 segments_len;

    seg = adt_getprop(adt, node, "segment-ranges", &segments_len);
    unsigned int count = segments_len / sizeof(*seg);

    for (unsigned int i = 0; i < count; i++) {
        u64 iova = seg[i].remap & ~asc_dram_mask;
        size_t len = ALIGN_UP(seg[i].size, SZ_16K);
        bool complete = true;
        for (size_t off = 0; off < len; off += SZ_16K) {
            void *want = (void *)(uintptr_t)(seg[i].phys + off);
            if (dart_translate_silent(dcp->dart_dcp, iova + off) != want) {
                complete = false;
                break;
            }
        }
        if (complete)
            continue;

        u32 flags = seg[i].unk == 1 ? 0b0100 : 0; /* firmware __TEXT */
        printf("dcp: Mapping segment #%u %lx -> %lx [%lx]\n", i, iova, seg[i].phys, len);
        dart_unmap(dcp->dart_dcp, iova, len);
        if (dart_map_flags(dcp->dart_dcp, iova, (void *)seg[i].phys, len, flags)) {
            printf("dcp: Failed to map segment\n");
            return -1;
        }
        created++;
    }

    return created;
}

static bool dcp_live_dma;

bool dcp_has_live_dma(void)
{
    return dcp_live_dma;
}

static bool dcp_stop_asc(dcp_dev_t *dcp)
{
    asc_cpu_stop(dcp->asc);
    u64 deadline = timeout_calculate(200000);
    while (asc_cpu_running(dcp->asc)) {
        if (timeout_expired(deadline)) {
            printf("dcp: ASC stop timed out; retaining DMA mappings\n");
            dcp_live_dma = true;
            return false;
        }
    }
    return true;
}

dcp_dev_t *dcp_init(const display_config_t *cfg)
{
    kboot_set_chosen("asahi,display-progress", "config-guard");
    u32 sid;
    bool m4_mini = chip_id == T8132 && adt_is_compatible(adt, 0, "J773gAP");
    bool m4_j604 = chip_id == T8132 &&
            (adt_is_compatible(adt, 0, "J604AP") ||
             adt_is_compatible(adt, 0, "apple,j604"));
    bool m4_board = m4_mini || m4_j604;
    bool has_dptx = cfg && cfg->dptx_phy[0];
    bool live_session = false;
    asc_dev_t *asc_early = NULL;

    if (cfg && (has_dptx || cfg->dcp[0])) {
        if (has_dptx && !m4_board && os_firmware.version != V13_5) {
            printf("dcp: dtpx-port is only supported with V13_5 OS firmware.\n");
            return NULL;
        }

        strncpy(dcp_pmgr_dev, cfg->pmgr_dev, sizeof(dcp_pmgr_dev) - 1);
        dcp_pmgr_dev[sizeof(dcp_pmgr_dev) - 1] = '\0';
        dcp_die = cfg->die;
        bool dcp_was_active = m4_board && pmgr_adt_power_is_active(cfg->dcp) == 1;
        int ps_slice_dcp = m4_j604 ? dcp_dart_prot_slice(cfg->dcp_dart) : -1;
        int ps_slice_disp = m4_j604 ? dcp_dart_prot_slice(cfg->disp_dart) : -1;
        u32 ps_saved_dcp = 0, ps_saved_disp = 0;
        int ps_cleared_dcp = 0, ps_cleared_disp = 0;
        bool internal_panel = !has_dptx && cfg && cfg->dcp_index == 0;
        u32 pmc_saved = 0;
        int pmc_saved_valid = 0;
        kboot_set_chosen("asahi,display-progress", "hdmi-clock");
        if (m4_board && dcp_was_active) {
            asc_early = asc_init(cfg->dcp);
            if (asc_early)
                live_session = dcp_was_active && asc_cpu_running(asc_early);
        }
        if (live_session) {
            printf("dcp: adopting live running DCP session\n");
        } else {
            if (pmgr_adt_power_enable(cfg->dcp) < 0 ||
                    (has_dptx && pmgr_adt_power_enable(cfg->dptx_phy) < 0))
                return NULL;
        }
        if (!live_session && dcp_was_active) {
            printf("dcp: power-cycling active DCP domain\n");
            if (internal_panel && m4_j604 &&
                    pmgr_pmc_disp0_off(&pmc_saved) == 0)
                pmc_saved_valid = 1;
            if (ps_slice_dcp >= 0 &&
                    pmgr_ps_prot_clear((u32)ps_slice_dcp, &ps_saved_dcp) == 0)
                ps_cleared_dcp = 1;
            if (ps_slice_disp >= 0 &&
                    pmgr_ps_prot_clear((u32)ps_slice_disp, &ps_saved_disp) == 0)
                ps_cleared_disp = 1;
            if (pmgr_adt_power_disable(cfg->dcp) < 0) {
                printf("dcp: failed to power down active DCP domain\n");
                if (pmc_saved_valid)
                    pmgr_pmc_disp0_on(pmc_saved);
                if (ps_cleared_disp)
                    pmgr_ps_prot_restore((u32)ps_slice_disp, ps_saved_disp);
                if (ps_cleared_dcp)
                    pmgr_ps_prot_restore((u32)ps_slice_dcp, ps_saved_dcp);
                return NULL;
            }
            mdelay(5);
            if (pmgr_adt_power_enable(cfg->dcp) < 0) {
                printf("dcp: failed to re-enable DCP domain\n");
                if (pmc_saved_valid)
                    pmgr_pmc_disp0_on(pmc_saved);
                if (ps_cleared_disp)
                    pmgr_ps_prot_restore((u32)ps_slice_disp, ps_saved_disp);
                if (ps_cleared_dcp)
                    pmgr_ps_prot_restore((u32)ps_slice_dcp, ps_saved_dcp);
                return NULL;
            }
            if (pmc_saved_valid)
                pmgr_pmc_disp0_on(pmc_saved);
            if (ps_cleared_dcp)
                pmgr_ps_prot_restore((u32)ps_slice_dcp, ps_saved_dcp);
            if (ps_cleared_disp)
                pmgr_ps_prot_restore((u32)ps_slice_disp, ps_saved_disp);
        }
        if (!live_session) {
            if (internal_panel && m4_j604)
                (void)pmgr_pmc_disp0_init();
        }
        if (m4_board && (pmgr_adt_power_is_active(cfg->dcp) != 1 ||
                        (has_dptx && pmgr_adt_power_is_active(cfg->dptx_phy) != 1))) {
            printf("dcp: display or PHY power domain is not active\n");
            return NULL;
        }
        if (cfg->dpxbar_state >= 0) {
            if (m4_dpxbar_set_dpphy_state(cfg->dpxbar_base,
                    (u32)cfg->dpxbar_state) < 0) {
                printf("dcp: failed to route display crossbar\n");
                return NULL;
            }
        }
        mdelay(25);
    }

    int dart_node = adt_path_offset(adt, cfg->dcp_dart);
    int node = adt_first_child_offset(adt, dart_node);
    if (node < 0) {
        printf("dcp: mapper-dcp* not found!\n");
        return NULL;
    }
    if (ADT_GETPROP(adt, node, "reg", &sid) < 0) {
        printf("dcp: failed to read dart stream ID!\n");
        return NULL;
    }

    dcp_dev_t *dcp = calloc(1, sizeof(dcp_dev_t));
    if (!dcp)
        return NULL;

    if (m4_mini && has_dptx) {
        kboot_set_chosen("asahi,display-progress", "hdmi-phy");
        dcp->phy = dptx_phy_init(cfg->dptx_phy, cfg->dcp_index);
        if (!dcp->phy)
            goto out_free;
        if (cfg->dcp_index == 0 && cfg->dp2hdmi_gpio[0] &&
                dcp_m4_hdmi_power(cfg) != 0)
            goto out_free;
    }

    kboot_set_chosen("asahi,display-progress", "dcp-dart");
    dcp->dart_dcp = dart_init_adt(cfg->dcp_dart, 0, sid, true);
    if (!dcp->dart_dcp) {
        printf("dcp: failed to initialize DCP DART\n");
        goto out_free;
    }
    u64 vm_base = dart_vm_base(dcp->dart_dcp);
    dart_setup_pt_region(dcp->dart_dcp, cfg->dcp_dart, sid, vm_base);

    kboot_set_chosen("asahi,display-progress", "disp-dart");
    dcp->dart_disp = dart_init_adt(cfg->disp_dart, 0, 0, true);
    if (!dcp->dart_disp) {
        printf("dcp: failed to initialize DISP DART\n");
        goto out_dart_dcp;
    }
    // set disp0's page tables at dart-dcp's vm-base
    dart_setup_pt_region(dcp->dart_disp, cfg->disp_dart, 0, vm_base);

    dcp->iovad_dcp = iovad_init(vm_base + 0x10000000, vm_base + 0x20000000);

    kboot_set_chosen("asahi,display-progress", "firmware-mappings");
    int ret = 0;
    if (!live_session) {
        ret = dcp_create_firmware_mappings(cfg, dcp);
        if (ret < 0) {
            printf("dcp: failed to create firmware mappings\n");
            goto out_iovad;
        }
        if (ret > 0 || m4_board) {
            if (pmgr_reset(dcp_die, dcp_pmgr_dev) < 0)
                printf("dcp: warning: PMGR reset failed for %s\n", dcp_pmgr_dev);
        }
    }

    kboot_set_chosen("asahi,display-progress", "asc-init");
    dcp->asc = asc_early ? asc_early : asc_init(cfg->dcp);
    asc_early = NULL;
    if (!dcp->asc) {
        printf("dcp: failed to initialize ASC\n");
        goto out_iovad;
    }

    kboot_set_chosen("asahi,display-progress", "rtkit-init");
    dcp->rtkit = rtkit_init("dcp", dcp->asc, dcp->dart_dcp, dcp->iovad_dcp, NULL, false);
    if (!dcp->rtkit) {
        printf("dcp: failed to initialize RTKit\n");
        goto out_iovad;
    }

    if (live_session)
        rtkit_set_skip_cpu_start(dcp->rtkit, true);
    rtkit_set_deadline(dcp->rtkit, 30000000);
    kboot_set_chosen("asahi,display-progress", "rtkit-boot");
    if (!rtkit_boot(dcp->rtkit)) {
        printf("dcp: failed to boot RTKit\n");
        goto out_rtkit;
    }

    kboot_set_chosen("asahi,display-progress", "afk-init");
    dcp->afk = afk_epic_init(dcp->rtkit);
    if (!dcp->afk) {
        printf("dcp: failed to initialize AFK\n");
        goto out_rtkit;
    }

    if (cfg && has_dptx) {
        int ret = dcp_hdmi_dptx_init(dcp, cfg);
        if (ret < 0)
            goto out_afk;
    }

    kboot_set_chosen("asahi,display-progress", "dcp-ready");
    rtkit_set_deadline(dcp->rtkit, 0);
    return dcp;

out_afk:
    afk_epic_shutdown(dcp->afk);
out_rtkit:
    if (live_session) {
        dcp_live_dma = true;
        printf("dcp: retaining live session after failed M4 adoption\n");
        return NULL;
    }
    rtkit_set_deadline(dcp->rtkit, 5000000);
    if (!rtkit_quiesce(dcp->rtkit) && !dcp_stop_asc(dcp))
        return NULL;
    if (chip_id == T8132)
        goto out_retain;
    rtkit_free(dcp->rtkit);
    asc_free(dcp->asc);
out_iovad:
    if (chip_id == T8132)
        goto out_retain;
    iovad_shutdown(dcp->iovad_dcp, dcp->dart_dcp);
    dart_shutdown(dcp->dart_disp);
out_dart_dcp:
    if (chip_id == T8132)
        goto out_retain;
    dart_shutdown(dcp->dart_dcp);
out_free:
    dptx_phy_shutdown(dcp->phy);
    free(dcp);
    return NULL;

out_retain:
    dcp_live_dma = true;
    printf("dcp: retaining DMA mappings after failed M4 initialization\n");
    return NULL;
}

int dcp_shutdown(dcp_dev_t *dcp, bool sleep)
{
    /* dcp/dcp0 on desktop M2 and M2 Pro/Max devices do not wake from sleep */
    if (dcp_system_shutdown(dcp->system_ep) == 0)
        dcp->system_ep = NULL;
    if (dcp_dptx_shutdown(dcp->dptx_ep) == 0)
        dcp->dptx_ep = NULL;
    if (dcp_dpav_shutdown(dcp->dpav_ep) == 0)
        dcp->dpav_ep = NULL;
    dcp_audio_shutdown(dcp);
    afk_epic_shutdown(dcp->afk);
    bool quiet;
    if (sleep) {
        quiet = rtkit_sleep(dcp->rtkit);
        if (quiet)
            pmgr_reset(dcp_die, dcp_pmgr_dev);
    } else {
        quiet = rtkit_quiesce(dcp->rtkit);
    }
    if (!quiet && !dcp_stop_asc(dcp))
        return -1;
    if (chip_id == T8132) {
        /* Scanout still needs its DART tables after the controller quiesces. */
        dcp_live_dma = true;
        printf("dcp: preserving display DMA mappings through U-Boot/kernel handoff\n");
        return 0;
    }
    dptx_phy_shutdown(dcp->phy);
    rtkit_free(dcp->rtkit);
    asc_free(dcp->asc);
    dart_shutdown(dcp->dart_disp);
    iovad_shutdown(dcp->iovad_dcp, dcp->dart_dcp);
    dart_shutdown(dcp->dart_dcp);
    free(dcp);

    return 0;
}
