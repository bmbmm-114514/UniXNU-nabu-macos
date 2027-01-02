/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Standalone host unit test for Sm8150VideoCc.c with GCC + VIDEOCC hardware register model. */

#include "Sm8150VideoCc.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t gcc[0x10000 / 4];
    uint32_t vcc[0x10000 / 4];
    uint64_t total_delay_us;

    /* Fault injection knobs */
    bool hwcg_qmip;
    bool fail_gcc_axic;
    bool fail_gcc_axi0;
    bool fail_pll_lock;
    bool fail_rcg_update;
    bool fail_venus_gdsc;
    bool fail_mvsc_clk;
    bool fail_vcodec0_gdsc;
    bool fail_mvs0_clk;
} hw_model_t;

static void hw_init(hw_model_t *m) {
    memset(m, 0, sizeof(*m));
    /* Reset defaults: all CBCRs halted (CLK_OFF=1), GDSCs collapsed (SW_COLLAPSE=1, PWR_ON=0). */
    const uint32_t gcc_cbcrs[] = {
        SM8150_GCC_VIDEO_AHB_CBCR,
        SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR,
        SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR,
        SM8150_GCC_VIDEO_AXI0_CBCR,
        SM8150_GCC_VIDEO_AXI1_CBCR,
        SM8150_GCC_VIDEO_AXIC_CBCR,
        SM8150_GCC_VIDEO_XO_CBCR,
    };
    for (size_t i = 0; i < sizeof(gcc_cbcrs) / sizeof(gcc_cbcrs[0]); ++i) {
        m->gcc[gcc_cbcrs[i] / 4] = SM8150_CBCR_CLK_OFF;
    }

    const uint32_t vcc_cbcrs[] = {
        SM8150_VIDEO_CC_MVSC_CORE_CBCR,
        SM8150_VIDEO_CC_MVS0_CORE_CBCR,
        SM8150_VIDEO_CC_MVS1_CORE_CBCR,
        SM8150_VIDEO_CC_IRIS_AHB_CBCR,
        SM8150_VIDEO_CC_XO_CBCR,
    };
    for (size_t i = 0; i < sizeof(vcc_cbcrs) / sizeof(vcc_cbcrs[0]); ++i) {
        m->vcc[vcc_cbcrs[i] / 4] = SM8150_CBCR_CLK_OFF;
    }

    m->vcc[SM8150_VIDEO_CC_VENUS_GDSCR / 4]   = SM8150_GDSC_SW_COLLAPSE;
    m->vcc[SM8150_VIDEO_CC_VCODEC0_GDSCR / 4] = SM8150_GDSC_SW_COLLAPSE;
    m->vcc[SM8150_VIDEO_CC_VCODEC1_GDSCR / 4] = SM8150_GDSC_SW_COLLAPSE;
}

static uint32_t model_gcc_read32(void *ctx, uint32_t off) {
    hw_model_t *m = (hw_model_t *)ctx;
    assert((off & 3u) == 0u && off < sizeof(m->gcc));
    return m->gcc[off / 4];
}

static void model_gcc_write32(void *ctx, uint32_t off, uint32_t val) {
    hw_model_t *m = (hw_model_t *)ctx;
    assert((off & 3u) == 0u && off < sizeof(m->gcc));
    if (off == SM8150_GCC_VIDEO_AXIC_CBCR && m->fail_gcc_axic) {
        m->gcc[off / 4] = (val & ~SM8150_CBCR_CLK_OFF) | SM8150_CBCR_CLK_OFF;
        return;
    }
    if (off == SM8150_GCC_VIDEO_AXI0_CBCR) {
        bool venus_on   = (m->vcc[SM8150_VIDEO_CC_VENUS_GDSCR / 4]   & SM8150_GDSC_PWR_ON) != 0u;
        bool vcodec0_on = (m->vcc[SM8150_VIDEO_CC_VCODEC0_GDSCR / 4] & SM8150_GDSC_PWR_ON) != 0u;
        if ((val & SM8150_CBCR_CLK_ENABLE) && (!venus_on || !vcodec0_on || m->fail_gcc_axi0)) {
            /* Real SM8150 silicon: AXI0 NOC handshake stalls with CLK_OFF=1 (0x80004221)
             * unless VENUS_GDSC and VCODEC0_GDSC are already PWR_ON=1. */
            m->gcc[off / 4] = val | SM8150_CBCR_CLK_OFF | (1u << 14);
            return;
        }
    }
    if (off == SM8150_GCC_VIDEO_AXI1_CBCR) {
        bool venus_on   = (m->vcc[SM8150_VIDEO_CC_VENUS_GDSCR / 4]   & SM8150_GDSC_PWR_ON) != 0u;
        bool vcodec1_on = (m->vcc[SM8150_VIDEO_CC_VCODEC1_GDSCR / 4] & SM8150_GDSC_PWR_ON) != 0u;
        if ((val & SM8150_CBCR_CLK_ENABLE) && (!venus_on || !vcodec1_on)) {
            m->gcc[off / 4] = val | SM8150_CBCR_CLK_OFF | (1u << 14);
            return;
        }
    }
    if (m->hwcg_qmip &&
        (off == SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR ||
         off == SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR)) {
        /* Real SM8150 silicon: HW_CTL=1 keeps CLK_OFF=1 while idle even when CLK_ENABLE=1. */
        m->gcc[off / 4] = val | SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF;
        return;
    }
    if (val & SM8150_CBCR_CLK_ENABLE) {
        m->gcc[off / 4] = val & ~SM8150_CBCR_CLK_OFF;
    } else {
        m->gcc[off / 4] = val | SM8150_CBCR_CLK_OFF;
    }
}

static uint32_t model_vcc_read32(void *ctx, uint32_t off) {
    hw_model_t *m = (hw_model_t *)ctx;
    assert((off & 3u) == 0u && off < sizeof(m->vcc));
    return m->vcc[off / 4];
}

static void model_vcc_write32(void *ctx, uint32_t off, uint32_t val) {
    hw_model_t *m = (hw_model_t *)ctx;
    assert((off & 3u) == 0u && off < sizeof(m->vcc));
    m->vcc[off / 4] = val;

    /* Emulate Trion PLL lock on OPMODE=RUN (requires RESET_N=1). */
    if (off == SM8150_VIDEO_PLL0_OPMODE) {
        uint32_t *mode = &m->vcc[SM8150_VIDEO_PLL0_MODE / 4];
        if ((val & SM8150_PLL_OPMODE_RUN) && (*mode & SM8150_PLL_RESET_N) && !m->fail_pll_lock) {
            *mode |= SM8150_PLL_LOCK_DET;
            m->vcc[SM8150_VIDEO_PLL0_STATUS / 4] |= SM8150_TRION_PCAL_DONE;
        } else {
            *mode &= ~SM8150_PLL_LOCK_DET;
        }
        return;
    }

    /* Emulate RCG CMD_UPDATE self-clearing. */
    if (off == SM8150_VIDEO_CC_IRIS_CMD_RCGR) {
        if ((val & SM8150_RCG_CMD_UPDATE) && !m->fail_rcg_update) {
            m->vcc[off / 4] &= ~SM8150_RCG_CMD_UPDATE;
        }
        return;
    }

    /* Emulate GDSCs: clearing SW_COLLAPSE asserts PWR_ON.
     * Enforces teardown ordering: AXI0 must be disabled before collapsing VENUS/VCODEC0 GDSC. */
    if (off == SM8150_VIDEO_CC_VENUS_GDSCR) {
        if ((val & SM8150_GDSC_SW_COLLAPSE) == 0u && !m->fail_venus_gdsc) {
            m->vcc[off / 4] |= SM8150_GDSC_PWR_ON;
        } else {
            assert((m->gcc[SM8150_GCC_VIDEO_AXI0_CBCR / 4] & SM8150_CBCR_CLK_ENABLE) == 0u);
            m->vcc[off / 4] &= ~SM8150_GDSC_PWR_ON;
        }
        return;
    }
    if (off == SM8150_VIDEO_CC_VCODEC0_GDSCR) {
        if ((val & SM8150_GDSC_SW_COLLAPSE) == 0u && !m->fail_vcodec0_gdsc) {
            m->vcc[off / 4] |= SM8150_GDSC_PWR_ON;
        } else {
            assert((m->gcc[SM8150_GCC_VIDEO_AXI0_CBCR / 4] & SM8150_CBCR_CLK_ENABLE) == 0u);
            m->vcc[off / 4] &= ~SM8150_GDSC_PWR_ON;
        }
        return;
    }

    /* Emulate VIDEOCC CBCRs. */
    if (off == SM8150_VIDEO_CC_MVSC_CORE_CBCR ||
        off == SM8150_VIDEO_CC_MVS0_CORE_CBCR ||
        off == SM8150_VIDEO_CC_MVS1_CORE_CBCR ||
        off == SM8150_VIDEO_CC_IRIS_AHB_CBCR  ||
        off == SM8150_VIDEO_CC_XO_CBCR) {
        bool stall = (off == SM8150_VIDEO_CC_MVSC_CORE_CBCR && m->fail_mvsc_clk) ||
                     (off == SM8150_VIDEO_CC_MVS0_CORE_CBCR && m->fail_mvs0_clk);
        if ((val & SM8150_CBCR_CLK_ENABLE) && !stall) {
            m->vcc[off / 4] = val & ~SM8150_CBCR_CLK_OFF;
        } else {
            m->vcc[off / 4] = val | SM8150_CBCR_CLK_OFF;
        }
    }
}

static void model_udelay(void *ctx, uint32_t us) {
    hw_model_t *m = (hw_model_t *)ctx;
    m->total_delay_us += us;
}

static sm8150_videocc_ops_t make_ops(hw_model_t *m) {
    sm8150_videocc_ops_t ops = {
        .ctx = m,
        .gcc_read32 = model_gcc_read32,
        .gcc_write32 = model_gcc_write32,
        .videocc_read32 = model_vcc_read32,
        .videocc_write32 = model_vcc_write32,
        .udelay = model_udelay,
    };
    return ops;
}

static void test_enable_and_disable_200mhz(void) {
    hw_model_t m;
    hw_init(&m);
    sm8150_videocc_ops_t ops = make_ops(&m);

    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_OK);

    sm8150_videocc_state_t st;
    sm8150_videocc_dump_state(&ops, &st);

    /* Verify GCC clocks enabled & running (AXI1 skipped since VCODEC1 is off) */
    assert((st.gcc_video_ahb & SM8150_CBCR_CLK_ENABLE) != 0u);
    assert((st.gcc_video_xo & SM8150_CBCR_CLK_ENABLE) != 0u);
    assert((st.gcc_video_axic & SM8150_CBCR_CLK_OFF) == 0u);
    assert((st.gcc_video_axi0 & SM8150_CBCR_CLK_OFF) == 0u);
    assert((st.gcc_video_axi1 & SM8150_CBCR_CLK_ENABLE) == 0u);
    assert((st.gcc_video_axi1 & SM8150_CBCR_CLK_OFF) != 0u);

    /* Verify Trion PLL0 locked at 400 MHz (L=0x14, alpha=0xD555) */
    assert(st.pll_l_val == 0x14u);
    assert(st.pll_alpha_val == 0xD555u);
    assert(st.pll_opmode == SM8150_PLL_OPMODE_RUN);
    assert((st.pll_mode & SM8150_PLL_LOCK_DET) != 0u);
    assert((st.pll_mode & SM8150_PLL_OUTCTRL) != 0u);
    assert((m.vcc[SM8150_VIDEO_PLL0_USER_CTL / 4] & SM8150_PLL_OUT_MASK) == SM8150_PLL_OUT_MASK);

    /* Verify IRIS RCG set to PLL0 / 2 (src=1, pre_div=3 -> 0x103) */
    assert((st.iris_cfg_rcgr & 0x71fu) == 0x103u);
    assert((st.iris_cmd_rcgr & SM8150_RCG_CMD_UPDATE) == 0u);

    /* Verify GDSCs powered ON */
    assert((st.venus_gdscr & SM8150_GDSC_PWR_ON) != 0u);
    assert((st.venus_gdscr & SM8150_GDSC_SW_COLLAPSE) == 0u);
    assert((st.vcodec0_gdscr & SM8150_GDSC_PWR_ON) != 0u);
    assert((st.vcodec0_gdscr & SM8150_GDSC_SW_COLLAPSE) == 0u);

    /* Verify VIDEOCC branch clocks running */
    assert((st.iris_ahb_cbcr & SM8150_CBCR_CLK_OFF) == 0u);
    assert((st.mvsc_core_cbcr & SM8150_CBCR_CLK_OFF) == 0u);
    assert((st.mvs0_core_cbcr & SM8150_CBCR_CLK_OFF) == 0u);
    assert((st.xo_cbcr & SM8150_CBCR_CLK_ENABLE) != 0u);

    /* Clean disable */
    assert(sm8150_videocc_disable_core(&ops) == SM8150_VIDEOCC_OK);
    sm8150_videocc_dump_state(&ops, &st);

    assert((st.vcodec0_gdscr & SM8150_GDSC_PWR_ON) == 0u);
    assert((st.venus_gdscr & SM8150_GDSC_PWR_ON) == 0u);
    assert((st.iris_cfg_rcgr & SM8150_RCG_CFG_SRC_SEL_MASK) == 0u); /* parked on BI_TCXO */
    assert(st.pll_opmode == SM8150_PLL_OPMODE_STANDBY);
    assert((st.pll_mode & SM8150_PLL_OUTCTRL) == 0u);
    assert((st.gcc_video_axi0 & SM8150_CBCR_CLK_ENABLE) == 0u);
    assert((st.gcc_video_axic & SM8150_CBCR_CLK_ENABLE) == 0u);
    /* Critical GCC clocks must remain enabled */
    assert((st.gcc_video_ahb & SM8150_CBCR_CLK_ENABLE) != 0u);
    assert((st.gcc_video_xo & SM8150_CBCR_CLK_ENABLE) != 0u);
}

static void test_opp_444mhz(void) {
    hw_model_t m;
    hw_init(&m);
    sm8150_videocc_ops_t ops = make_ops(&m);

    assert(sm8150_videocc_enable_core_opp(&ops, SM8150_VIDEOCC_OPP_444MHZ) == SM8150_VIDEOCC_OK);
    sm8150_videocc_state_t st;
    sm8150_videocc_dump_state(&ops, &st);
    assert(st.pll_l_val == 0x2Eu);
    assert(st.pll_alpha_val == 0x4000u);
}

static void test_timeout_paths(void) {
    hw_model_t m;
    sm8150_videocc_ops_t ops = make_ops(&m);

    /* Invalid args */
    assert(sm8150_videocc_enable_core(NULL) == SM8150_VIDEOCC_ERR_ARG);
    assert(sm8150_videocc_enable_core_opp(&ops, (sm8150_videocc_opp_t)99) == SM8150_VIDEOCC_ERR_ARG);

    /* GCC clock timeout */
    hw_init(&m);
    m.fail_gcc_axic = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_GCC_CLK);

    /* PLL lock timeout */
    hw_init(&m);
    m.fail_pll_lock = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_PLL_LOCK);

    /* RCG update timeout */
    hw_init(&m);
    m.fail_rcg_update = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_RCG_UPDATE);

    /* VENUS_GDSC timeout */
    hw_init(&m);
    m.fail_venus_gdsc = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_VENUS_GDSC);

    /* MVSC core clock timeout */
    hw_init(&m);
    m.fail_mvsc_clk = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_CORE_CLK);

    /* VCODEC0_GDSC timeout */
    hw_init(&m);
    m.fail_vcodec0_gdsc = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_VCODEC0_GDSC);

    /* MVS0 core clock timeout */
    hw_init(&m);
    m.fail_mvs0_clk = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_VCODEC0_CLK);

    /* Post-GDSC AXI0 timeout */
    hw_init(&m);
    m.fail_gcc_axi0 = true;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_GCC_CLK);
}

static void test_hwcg_qmip_branches(void) {
    hw_model_t m;
    hw_init(&m);
    m.hwcg_qmip = true;
    m.gcc[SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR / 4]    = SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF;
    m.gcc[SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR / 4] = SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF;
    sm8150_videocc_ops_t ops = make_ops(&m);

    /* HW_CTL + CLK_OFF on 0xb010/0xb014 must succeed cleanly with settle delay. */
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_OK);
    sm8150_videocc_state_t st;
    sm8150_videocc_dump_state(&ops, &st);
    assert((st.gcc_qmip_cvp_ahb & (SM8150_CBCR_CLK_ENABLE | SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF)) ==
           (SM8150_CBCR_CLK_ENABLE | SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF));
    assert((st.gcc_qmip_vcodec_ahb & (SM8150_CBCR_CLK_ENABLE | SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF)) ==
           (SM8150_CBCR_CLK_ENABLE | SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF));
    assert((st.pll_mode & SM8150_PLL_LOCK_DET) != 0u);
    assert(m.total_delay_us >= 400u); /* at least 200us per HW_CTL branch */
    assert(sm8150_videocc_disable_core(&ops) == SM8150_VIDEOCC_OK);

    /* Non-HW_CTL stuck branch (0xb02c) must still return SM8150_VIDEOCC_ERR_GCC_CLK (-2). */
    hw_init(&m);
    m.hwcg_qmip = true;
    m.fail_gcc_axic = true;
    m.gcc[SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR / 4]    = SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF;
    m.gcc[SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR / 4] = SM8150_CBCR_HW_CTL | SM8150_CBCR_CLK_OFF;
    assert(sm8150_videocc_enable_core(&ops) == SM8150_VIDEOCC_ERR_GCC_CLK);
}

int main(void) {
    test_enable_and_disable_200mhz();
    test_opp_444mhz();
    test_hwcg_qmip_branches();
    test_timeout_paths();
    printf("test_sm8150_videocc: ALL TESTS PASSED\n");
    return 0;
}
