/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Video Clock & Power Domain Controller (GCC video branches + VIDEOCC). */

#include "Sm8150VideoCc.h"

#define POLL_STEP_US            10u
#define POLL_BRANCH_TIMEOUT_US  5000u
#define POLL_PLL_TIMEOUT_US     5000u
#define POLL_RCG_TIMEOUT_US     1000u
#define POLL_GDSC_TIMEOUT_US    5000u

typedef struct {
    uint32_t l_val;
    uint32_t alpha_val;
    uint32_t pre_div; /* RCG hid_div = (2 * h) - 1; h=2 -> pre_div=3 */
} opp_cfg_t;

static const opp_cfg_t kOppTable[] = {
    [SM8150_VIDEOCC_OPP_200MHZ] = { 0x14u, 0xD555u, 3u },
    [SM8150_VIDEOCC_OPP_240MHZ] = { 0x19u, 0x0000u, 3u },
    [SM8150_VIDEOCC_OPP_338MHZ] = { 0x23u, 0x3555u, 3u },
    [SM8150_VIDEOCC_OPP_365MHZ] = { 0x26u, 0x0555u, 3u },
    [SM8150_VIDEOCC_OPP_444MHZ] = { 0x2Eu, 0x4000u, 3u },
};

static bool ops_valid(const sm8150_videocc_ops_t *ops) {
    return ops && ops->gcc_read32 && ops->gcc_write32 &&
           ops->videocc_read32 && ops->videocc_write32 && ops->udelay;
}

static uint32_t gcc_rd(const sm8150_videocc_ops_t *ops, uint32_t off) {
    return ops->gcc_read32(ops->ctx, off);
}

static void gcc_wr(const sm8150_videocc_ops_t *ops, uint32_t off, uint32_t val) {
    ops->gcc_write32(ops->ctx, off, val);
}

static uint32_t vcc_rd(const sm8150_videocc_ops_t *ops, uint32_t off) {
    return ops->videocc_read32(ops->ctx, off);
}

static void vcc_wr(const sm8150_videocc_ops_t *ops, uint32_t off, uint32_t val) {
    ops->videocc_write32(ops->ctx, off, val);
}

static void vcc_rmw(const sm8150_videocc_ops_t *ops, uint32_t off, uint32_t mask, uint32_t val) {
    uint32_t cur = vcc_rd(ops, off);
    cur = (cur & ~mask) | (val & mask);
    vcc_wr(ops, off, cur);
}

static int enable_branch(const sm8150_videocc_ops_t *ops, bool is_gcc, uint32_t off, bool poll_halt) {
    uint32_t val = is_gcc ? gcc_rd(ops, off) : vcc_rd(ops, off);
    val |= SM8150_CBCR_CLK_ENABLE;
    if (is_gcc) {
        gcc_wr(ops, off, val);
    } else {
        vcc_wr(ops, off, val);
    }

    if (!poll_halt) {
        ops->udelay(ops->ctx, 50u);
        return SM8150_VIDEOCC_OK;
    }

    for (uint32_t waited = 0u; waited <= POLL_BRANCH_TIMEOUT_US; waited += POLL_STEP_US) {
        uint32_t cur = is_gcc ? gcc_rd(ops, off) : vcc_rd(ops, off);
        if ((cur & SM8150_CBCR_CLK_OFF) == 0u) {
            return SM8150_VIDEOCC_OK;
        }
        if ((cur & SM8150_CBCR_HW_CTL) != 0u) {
            /* Hardware-clock-gated branch (hwcg_bit=1, e.g. GCC_QMIP_VIDEO_*_AHB):
             * CLK_OFF stays 1 while idle; Linux clk_branch_wait() skips halt poll
             * when HW_CTL is set. Settle briefly and treat as active on demand. */
            ops->udelay(ops->ctx, 200u);
            return SM8150_VIDEOCC_OK;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
    return is_gcc ? SM8150_VIDEOCC_ERR_GCC_CLK : SM8150_VIDEOCC_ERR_CORE_CLK;
}

static void disable_branch(const sm8150_videocc_ops_t *ops, bool is_gcc, uint32_t off, bool poll_halt) {
    uint32_t val = is_gcc ? gcc_rd(ops, off) : vcc_rd(ops, off);
    val &= ~SM8150_CBCR_CLK_ENABLE;
    if (is_gcc) {
        gcc_wr(ops, off, val);
    } else {
        vcc_wr(ops, off, val);
    }

    if (!poll_halt) {
        ops->udelay(ops->ctx, 50u);
        return;
    }

    for (uint32_t waited = 0u; waited <= POLL_BRANCH_TIMEOUT_US; waited += POLL_STEP_US) {
        uint32_t cur = is_gcc ? gcc_rd(ops, off) : vcc_rd(ops, off);
        if ((cur & SM8150_CBCR_CLK_OFF) != 0u || (cur & SM8150_CBCR_HW_CTL) != 0u) {
            return;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
}

static int rcg_update(const sm8150_videocc_ops_t *ops, uint32_t cmd_off) {
    vcc_rmw(ops, cmd_off, SM8150_RCG_CMD_UPDATE, SM8150_RCG_CMD_UPDATE);
    for (uint32_t waited = 0u; waited <= POLL_RCG_TIMEOUT_US; waited += POLL_STEP_US) {
        if ((vcc_rd(ops, cmd_off) & SM8150_RCG_CMD_UPDATE) == 0u) {
            return SM8150_VIDEOCC_OK;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
    return SM8150_VIDEOCC_ERR_RCG_UPDATE;
}

static int gdsc_enable(const sm8150_videocc_ops_t *ops, uint32_t gdscr_off, int err_code) {
    vcc_rmw(ops, gdscr_off, SM8150_GDSC_SW_COLLAPSE, 0u);
    for (uint32_t waited = 0u; waited <= POLL_GDSC_TIMEOUT_US; waited += POLL_STEP_US) {
        if ((vcc_rd(ops, gdscr_off) & SM8150_GDSC_PWR_ON) != 0u) {
            ops->udelay(ops->ctx, 2u);
            return SM8150_VIDEOCC_OK;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
    return err_code;
}

static void gdsc_disable(const sm8150_videocc_ops_t *ops, uint32_t gdscr_off) {
    vcc_rmw(ops, gdscr_off, SM8150_GDSC_SW_COLLAPSE, SM8150_GDSC_SW_COLLAPSE);
    for (uint32_t waited = 0u; waited <= POLL_GDSC_TIMEOUT_US; waited += POLL_STEP_US) {
        if ((vcc_rd(ops, gdscr_off) & SM8150_GDSC_PWR_ON) == 0u) {
            return;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
}

static int trion_pll_wait_lock(const sm8150_videocc_ops_t *ops) {
    for (uint32_t waited = 0u; waited <= POLL_PLL_TIMEOUT_US; waited += POLL_STEP_US) {
        if ((vcc_rd(ops, SM8150_VIDEO_PLL0_MODE) & SM8150_PLL_LOCK_DET) != 0u) {
            return SM8150_VIDEOCC_OK;
        }
        ops->udelay(ops->ctx, POLL_STEP_US);
    }
    return SM8150_VIDEOCC_ERR_PLL_LOCK;
}

static bool trion_pll_is_enabled(const sm8150_videocc_ops_t *ops) {
    uint32_t mode = vcc_rd(ops, SM8150_VIDEO_PLL0_MODE);
    uint32_t opmode = vcc_rd(ops, SM8150_VIDEO_PLL0_OPMODE);
    return ((opmode & SM8150_PLL_OPMODE_RUN) != 0u) && ((mode & SM8150_PLL_OUTCTRL) != 0u);
}

static int trion_pll_configure_and_enable(const sm8150_videocc_ops_t *ops, const opp_cfg_t *cfg) {
    if (!trion_pll_is_enabled(ops)) {
        /* Exact clk_trion_pll_configure() sequence from Linux clk-alpha-pll.c */
        vcc_wr(ops, SM8150_VIDEO_PLL0_L_VAL, cfg->l_val);
        vcc_wr(ops, SM8150_VIDEO_PLL0_CAL_L_VAL, SM8150_TRION_PLL_CAL_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_ALPHA_VAL, cfg->alpha_val);
        vcc_wr(ops, SM8150_VIDEO_PLL0_CONFIG_CTL, SM8150_VIDEO_PLL0_CONFIG_CTL_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_CONFIG_CTL_U, SM8150_VIDEO_PLL0_CONFIG_CTL_HI_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_CONFIG_CTL_U1, SM8150_VIDEO_PLL0_CONFIG_CTL_HI1_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_USER_CTL_U, SM8150_VIDEO_PLL0_USER_CTL_HI_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_USER_CTL_U1, SM8150_VIDEO_PLL0_USER_CTL_HI1_VAL);
        vcc_wr(ops, SM8150_VIDEO_PLL0_TEST_CTL_U1, SM8150_VIDEO_PLL0_TEST_CTL_HI1_VAL);

        vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_UPDATE_BYPASS, SM8150_PLL_UPDATE_BYPASS);
        vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_OUTCTRL, 0u);
        vcc_wr(ops, SM8150_VIDEO_PLL0_OPMODE, SM8150_PLL_OPMODE_STANDBY);
        vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_RESET_N, SM8150_PLL_RESET_N);
    }

    /* clk_trion_pll_enable(): RUN -> wait LOCK_DET -> USER_CTL outputs -> OUTCTRL */
    vcc_wr(ops, SM8150_VIDEO_PLL0_OPMODE, SM8150_PLL_OPMODE_RUN);
    int rc = trion_pll_wait_lock(ops);
    if (rc != SM8150_VIDEOCC_OK) {
        return rc;
    }

    vcc_rmw(ops, SM8150_VIDEO_PLL0_USER_CTL, SM8150_PLL_OUT_MASK, SM8150_PLL_OUT_MASK);
    vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_OUTCTRL, SM8150_PLL_OUTCTRL);
    return SM8150_VIDEOCC_OK;
}

static void trion_pll_disable(const sm8150_videocc_ops_t *ops) {
    /* Exact clk_trion_pll_disable() sequence from Linux clk-alpha-pll.c */
    vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_OUTCTRL, 0u);
    vcc_rmw(ops, SM8150_VIDEO_PLL0_USER_CTL, SM8150_PLL_OUT_MASK, 0u);
    vcc_wr(ops, SM8150_VIDEO_PLL0_OPMODE, SM8150_PLL_OPMODE_STANDBY);
    vcc_rmw(ops, SM8150_VIDEO_PLL0_MODE, SM8150_PLL_RESET_N, SM8150_PLL_RESET_N);
}

int sm8150_videocc_enable_core_opp(const sm8150_videocc_ops_t *ops, sm8150_videocc_opp_t opp) {
    if (!ops_valid(ops)) {
        return SM8150_VIDEOCC_ERR_ARG;
    }
    if ((unsigned)opp >= (sizeof(kOppTable) / sizeof(kOppTable[0]))) {
        return SM8150_VIDEOCC_ERR_ARG;
    }

    const opp_cfg_t *cfg = &kOppTable[opp];
    int rc;

    /* 1. Enable pre-GDSC GCC video clocks (AHB & XO use BRANCH_HALT_DELAY per gcc-sm8150.c).
     *    NOTE: GCC_VIDEO_AXI0_CBCR (0xb024) has a NOC handshake dependency on
     *    VENUS_GDSC + VCODEC0_GDSC and MUST be enabled AFTER those GDSCs report PWR_ON=1.
     *    GCC_VIDEO_AXI1_CBCR (0xb028) belongs to VCODEC1 (encoder) and is skipped here. */
    (void)enable_branch(ops, true, SM8150_GCC_VIDEO_XO_CBCR, false);
    (void)enable_branch(ops, true, SM8150_GCC_VIDEO_AHB_CBCR, false);

    rc = enable_branch(ops, true, SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;
    rc = enable_branch(ops, true, SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;
    rc = enable_branch(ops, true, SM8150_GCC_VIDEO_AXIC_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    /* 2. Keep VIDEO_CC_XO_CLK ALWAYS-ON (videocc-sm8150.c probe), lock VIDEO_PLL0,
     *    and switch VIDEO_CC_IRIS_CLK_SRC to VIDEO_PLL0_OUT_MAIN with pre_div. */
    vcc_rmw(ops, SM8150_VIDEO_CC_XO_CBCR, SM8150_CBCR_CLK_ENABLE, SM8150_CBCR_CLK_ENABLE);

    rc = trion_pll_configure_and_enable(ops, cfg);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    uint32_t rcg_cfg = (SM8150_IRIS_SRC_VIDEO_PLL0 << SM8150_RCG_CFG_SRC_SEL_SHIFT) |
                       (cfg->pre_div & SM8150_RCG_CFG_SRC_DIV_MASK);
    vcc_rmw(ops, SM8150_VIDEO_CC_IRIS_CFG_RCGR,
            SM8150_RCG_CFG_SRC_SEL_MASK | SM8150_RCG_CFG_SRC_DIV_MASK, rcg_cfg);
    rc = rcg_update(ops, SM8150_VIDEO_CC_IRIS_CMD_RCGR);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    /* 3. Power on VENUS_GDSC + VCODEC0_GDSC and enable VIDEOCC core branch clocks. */
    rc = gdsc_enable(ops, SM8150_VIDEO_CC_VENUS_GDSCR, SM8150_VIDEOCC_ERR_VENUS_GDSC);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    rc = enable_branch(ops, false, SM8150_VIDEO_CC_IRIS_AHB_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;
    rc = enable_branch(ops, false, SM8150_VIDEO_CC_MVSC_CORE_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    rc = gdsc_enable(ops, SM8150_VIDEO_CC_VCODEC0_GDSCR, SM8150_VIDEOCC_ERR_VCODEC0_GDSC);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    rc = enable_branch(ops, false, SM8150_VIDEO_CC_MVS0_CORE_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return SM8150_VIDEOCC_ERR_VCODEC0_CLK;

    /* 4. Now that VENUS_GDSC + VCODEC0_GDSC are PWR_ON=1, enable GCC_VIDEO_AXI0_CBCR. */
    rc = enable_branch(ops, true, SM8150_GCC_VIDEO_AXI0_CBCR, true);
    if (rc != SM8150_VIDEOCC_OK) return rc;

    return SM8150_VIDEOCC_OK;
}

int sm8150_videocc_enable_core(const sm8150_videocc_ops_t *ops) {
    return sm8150_videocc_enable_core_opp(ops, SM8150_VIDEOCC_OPP_200MHZ);
}

int sm8150_videocc_disable_core(const sm8150_videocc_ops_t *ops) {
    if (!ops_valid(ops)) {
        return SM8150_VIDEOCC_ERR_ARG;
    }

    /* Reverse teardown: AXI0 -> VCODEC0 -> VENUS core -> RCG park -> PLL0 -> pre-GDSC GCC branches. */
    disable_branch(ops, true, SM8150_GCC_VIDEO_AXI0_CBCR, true);

    disable_branch(ops, false, SM8150_VIDEO_CC_MVS0_CORE_CBCR, false);
    gdsc_disable(ops, SM8150_VIDEO_CC_VCODEC0_GDSCR);

    disable_branch(ops, false, SM8150_VIDEO_CC_MVSC_CORE_CBCR, true);
    disable_branch(ops, false, SM8150_VIDEO_CC_IRIS_AHB_CBCR, false);
    gdsc_disable(ops, SM8150_VIDEO_CC_VENUS_GDSCR);

    /* Park IRIS_CLK_SRC back to BI_TCXO (div 1) before stopping PLL0. */
    vcc_rmw(ops, SM8150_VIDEO_CC_IRIS_CFG_RCGR,
            SM8150_RCG_CFG_SRC_SEL_MASK | SM8150_RCG_CFG_SRC_DIV_MASK,
            SM8150_IRIS_SRC_BI_TCXO << SM8150_RCG_CFG_SRC_SEL_SHIFT);
    (void)rcg_update(ops, SM8150_VIDEO_CC_IRIS_CMD_RCGR);

    trion_pll_disable(ops);

    /* Disable non-critical GCC branches; leave GCC_VIDEO_AHB & GCC_VIDEO_XO enabled (CLK_IS_CRITICAL). */
    disable_branch(ops, true, SM8150_GCC_VIDEO_AXIC_CBCR, true);
    disable_branch(ops, true, SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR, true);
    disable_branch(ops, true, SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR, true);

    return SM8150_VIDEOCC_OK;
}

void sm8150_videocc_dump_state(const sm8150_videocc_ops_t *ops, sm8150_videocc_state_t *out) {
    if (!ops_valid(ops) || !out) {
        return;
    }
    out->gcc_video_ahb       = gcc_rd(ops, SM8150_GCC_VIDEO_AHB_CBCR);
    out->gcc_video_xo        = gcc_rd(ops, SM8150_GCC_VIDEO_XO_CBCR);
    out->gcc_qmip_cvp_ahb    = gcc_rd(ops, SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR);
    out->gcc_qmip_vcodec_ahb = gcc_rd(ops, SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR);
    out->gcc_video_axic      = gcc_rd(ops, SM8150_GCC_VIDEO_AXIC_CBCR);
    out->gcc_video_axi0      = gcc_rd(ops, SM8150_GCC_VIDEO_AXI0_CBCR);
    out->gcc_video_axi1      = gcc_rd(ops, SM8150_GCC_VIDEO_AXI1_CBCR);

    out->pll_mode            = vcc_rd(ops, SM8150_VIDEO_PLL0_MODE);
    out->pll_opmode          = vcc_rd(ops, SM8150_VIDEO_PLL0_OPMODE);
    out->pll_status          = vcc_rd(ops, SM8150_VIDEO_PLL0_STATUS);
    out->pll_l_val           = vcc_rd(ops, SM8150_VIDEO_PLL0_L_VAL);
    out->pll_alpha_val       = vcc_rd(ops, SM8150_VIDEO_PLL0_ALPHA_VAL);

    out->iris_cmd_rcgr       = vcc_rd(ops, SM8150_VIDEO_CC_IRIS_CMD_RCGR);
    out->iris_cfg_rcgr       = vcc_rd(ops, SM8150_VIDEO_CC_IRIS_CFG_RCGR);

    out->venus_gdscr         = vcc_rd(ops, SM8150_VIDEO_CC_VENUS_GDSCR);
    out->vcodec0_gdscr       = vcc_rd(ops, SM8150_VIDEO_CC_VCODEC0_GDSCR);
    out->vcodec1_gdscr       = vcc_rd(ops, SM8150_VIDEO_CC_VCODEC1_GDSCR);

    out->mvsc_core_cbcr      = vcc_rd(ops, SM8150_VIDEO_CC_MVSC_CORE_CBCR);
    out->mvs0_core_cbcr      = vcc_rd(ops, SM8150_VIDEO_CC_MVS0_CORE_CBCR);
    out->mvs1_core_cbcr      = vcc_rd(ops, SM8150_VIDEO_CC_MVS1_CORE_CBCR);
    out->iris_ahb_cbcr       = vcc_rd(ops, SM8150_VIDEO_CC_IRIS_AHB_CBCR);
    out->xo_cbcr             = vcc_rd(ops, SM8150_VIDEO_CC_XO_CBCR);
}
