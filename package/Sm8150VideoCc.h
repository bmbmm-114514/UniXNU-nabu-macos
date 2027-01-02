/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Video Clock & Power Domain Controller (GCC video branches + VIDEOCC).
 *
 * Register offsets and bit definitions cross-checked against Linux 6.18.39:
 *   - drivers/clk/qcom/gcc-sm8150.c
 *   - drivers/clk/qcom/videocc-sm8150.c
 *   - drivers/clk/qcom/clk-alpha-pll.c (CLK_ALPHA_PLL_TYPE_TRION)
 *   - drivers/clk/qcom/clk-branch.h
 *   - drivers/clk/qcom/clk-rcg2.c
 *   - drivers/clk/qcom/gdsc.c
 */
#ifndef SM8150_VIDEOCC_H
#define SM8150_VIDEOCC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Physical MMIO bases on SM8150 */
#define SM8150_GCC_PHYS_BASE            0x00100000ULL
#define SM8150_GCC_MMIO_SIZE            0x00010000u
#define SM8150_VIDEOCC_PHYS_BASE        0x0ab00000ULL
#define SM8150_VIDEOCC_MMIO_SIZE        0x00010000u

/* GCC video branch CBCR offsets (gcc-sm8150.c) */
#define SM8150_GCC_VIDEO_AHB_CBCR               0xb004u /* BRANCH_HALT_DELAY, critical */
#define SM8150_GCC_QMIP_VIDEO_CVP_AHB_CBCR      0xb010u /* BRANCH_HALT */
#define SM8150_GCC_QMIP_VIDEO_VCODEC_AHB_CBCR   0xb014u /* BRANCH_HALT */
#define SM8150_GCC_VIDEO_AXI0_CBCR              0xb024u /* BRANCH_HALT */
#define SM8150_GCC_VIDEO_AXI1_CBCR              0xb028u /* BRANCH_HALT */
#define SM8150_GCC_VIDEO_AXIC_CBCR              0xb02cu /* BRANCH_HALT */
#define SM8150_GCC_VIDEO_XO_CBCR                0xb040u /* BRANCH_HALT_DELAY, critical */

/* Common CBCR bits (clk-branch.h) */
#define SM8150_CBCR_CLK_ENABLE          (1u << 0)
#define SM8150_CBCR_HW_CTL              (1u << 1)
#define SM8150_CBCR_CLK_OFF             (1u << 31)

/* VIDEOCC Trion Alpha PLL0 offsets (videocc-sm8150.c: offset=0x42c, CLK_ALPHA_PLL_TYPE_TRION) */
#define SM8150_VIDEO_PLL0_BASE          0x042cu
#define SM8150_VIDEO_PLL0_MODE          (SM8150_VIDEO_PLL0_BASE + 0x00u)
#define SM8150_VIDEO_PLL0_L_VAL         (SM8150_VIDEO_PLL0_BASE + 0x04u)
#define SM8150_VIDEO_PLL0_CAL_L_VAL     (SM8150_VIDEO_PLL0_BASE + 0x08u)
#define SM8150_VIDEO_PLL0_USER_CTL      (SM8150_VIDEO_PLL0_BASE + 0x0cu)
#define SM8150_VIDEO_PLL0_USER_CTL_U    (SM8150_VIDEO_PLL0_BASE + 0x10u)
#define SM8150_VIDEO_PLL0_USER_CTL_U1   (SM8150_VIDEO_PLL0_BASE + 0x14u)
#define SM8150_VIDEO_PLL0_CONFIG_CTL    (SM8150_VIDEO_PLL0_BASE + 0x18u)
#define SM8150_VIDEO_PLL0_CONFIG_CTL_U  (SM8150_VIDEO_PLL0_BASE + 0x1cu)
#define SM8150_VIDEO_PLL0_CONFIG_CTL_U1 (SM8150_VIDEO_PLL0_BASE + 0x20u)
#define SM8150_VIDEO_PLL0_TEST_CTL      (SM8150_VIDEO_PLL0_BASE + 0x24u)
#define SM8150_VIDEO_PLL0_TEST_CTL_U    (SM8150_VIDEO_PLL0_BASE + 0x28u)
#define SM8150_VIDEO_PLL0_TEST_CTL_U1   (SM8150_VIDEO_PLL0_BASE + 0x2cu)
#define SM8150_VIDEO_PLL0_STATUS        (SM8150_VIDEO_PLL0_BASE + 0x30u)
#define SM8150_VIDEO_PLL0_OPMODE        (SM8150_VIDEO_PLL0_BASE + 0x38u)
#define SM8150_VIDEO_PLL0_ALPHA_VAL     (SM8150_VIDEO_PLL0_BASE + 0x40u)

/* Trion PLL register bit masks & constants (clk-alpha-pll.c) */
#define SM8150_PLL_OUTCTRL              (1u << 0)
#define SM8150_PLL_RESET_N              (1u << 2)
#define SM8150_PLL_VOTE_FSM_ENA         (1u << 20)
#define SM8150_PLL_UPDATE               (1u << 22)
#define SM8150_PLL_UPDATE_BYPASS        (1u << 23)
#define SM8150_PLL_ACK_LATCH            (1u << 29)
#define SM8150_PLL_ACTIVE_FLAG          (1u << 30)
#define SM8150_PLL_LOCK_DET             (1u << 31)

#define SM8150_PLL_OUT_MASK             0x7u
#define SM8150_PLL_OPMODE_STANDBY       0x0u
#define SM8150_PLL_OPMODE_RUN           0x1u
#define SM8150_TRION_PLL_CAL_VAL        0x44u
#define SM8150_TRION_PCAL_DONE          (1u << 26)

/* Trion PLL0 static configuration values (videocc-sm8150.c) */
#define SM8150_VIDEO_PLL0_CONFIG_CTL_VAL     0x20485699u
#define SM8150_VIDEO_PLL0_CONFIG_CTL_HI_VAL  0x00002267u
#define SM8150_VIDEO_PLL0_CONFIG_CTL_HI1_VAL 0x00000024u
#define SM8150_VIDEO_PLL0_TEST_CTL_HI1_VAL   0x00000020u
#define SM8150_VIDEO_PLL0_USER_CTL_VAL       0x00000000u
#define SM8150_VIDEO_PLL0_USER_CTL_HI_VAL    0x00000805u
#define SM8150_VIDEO_PLL0_USER_CTL_HI1_VAL   0x000000D0u

/* VIDEO_CC_IRIS_CLK_SRC RCG2 (videocc-sm8150.c) */
#define SM8150_VIDEO_CC_IRIS_CMD_RCGR   0x07f0u
#define SM8150_VIDEO_CC_IRIS_CFG_RCGR   0x07f4u
#define SM8150_RCG_CMD_UPDATE           (1u << 0)
#define SM8150_RCG_CMD_ROOT_EN          (1u << 1)
#define SM8150_RCG_CFG_SRC_SEL_SHIFT    8u
#define SM8150_RCG_CFG_SRC_SEL_MASK     (0x7u << SM8150_RCG_CFG_SRC_SEL_SHIFT)
#define SM8150_RCG_CFG_SRC_DIV_MASK     0x1fu
#define SM8150_IRIS_SRC_BI_TCXO         0u
#define SM8150_IRIS_SRC_VIDEO_PLL0      1u

/* VIDEOCC GDSCs (videocc-sm8150.c, gdsc.c) */
#define SM8150_VIDEO_CC_VENUS_GDSCR     0x0814u
#define SM8150_VIDEO_CC_VCODEC0_GDSCR   0x0874u
#define SM8150_VIDEO_CC_VCODEC1_GDSCR   0x08b4u
#define SM8150_GDSC_SW_COLLAPSE         (1u << 0)
#define SM8150_GDSC_HW_CONTROL          (1u << 1)
#define SM8150_GDSC_PWR_ON              (1u << 31)

/* VIDEOCC branch CBCRs (videocc-sm8150.c) */
#define SM8150_VIDEO_CC_MVSC_CORE_CBCR  0x0850u /* BRANCH_HALT */
#define SM8150_VIDEO_CC_MVS0_CORE_CBCR  0x0890u /* BRANCH_VOTED */
#define SM8150_VIDEO_CC_MVS1_CORE_CBCR  0x08d0u /* BRANCH_VOTED */
#define SM8150_VIDEO_CC_IRIS_AHB_CBCR   0x08f4u /* BRANCH_VOTED */
#define SM8150_VIDEO_CC_XO_CBCR         0x0984u /* ALWAYS-ON keepalive */

/* VIDEOCC block reset registers (videocc-sm8150.c) */
#define SM8150_VIDEO_CC_MVSC_BCR        0x0810u
#define SM8150_VIDEO_CC_MVS0_BCR        0x0870u
#define SM8150_VIDEO_CC_MVS1_BCR        0x08b0u
#define SM8150_VIDEO_CC_INTERFACE_BCR   0x08f0u

/* Error codes */
enum {
    SM8150_VIDEOCC_OK               = 0,
    SM8150_VIDEOCC_ERR_ARG          = -1,
    SM8150_VIDEOCC_ERR_GCC_CLK      = -2,
    SM8150_VIDEOCC_ERR_PLL_LOCK     = -3,
    SM8150_VIDEOCC_ERR_RCG_UPDATE   = -4,
    SM8150_VIDEOCC_ERR_VENUS_GDSC   = -5,
    SM8150_VIDEOCC_ERR_CORE_CLK     = -6,
    SM8150_VIDEOCC_ERR_VCODEC0_GDSC = -7,
    SM8150_VIDEOCC_ERR_VCODEC0_CLK  = -8,
};

/* Safe OPP presets for VIDEO_CC_IRIS_CLK_SRC (all use VIDEO_PLL0_OUT_MAIN / 2) */
typedef enum {
    SM8150_VIDEOCC_OPP_200MHZ = 0,  /* VCO 400 MHz: L=0x14, alpha=0xD555 */
    SM8150_VIDEOCC_OPP_240MHZ = 1,  /* VCO 480 MHz: L=0x19, alpha=0x0000 */
    SM8150_VIDEOCC_OPP_338MHZ = 2,  /* VCO 676 MHz: L=0x23, alpha=0x3555 */
    SM8150_VIDEOCC_OPP_365MHZ = 3,  /* VCO 730 MHz: L=0x26, alpha=0x0555 */
    SM8150_VIDEOCC_OPP_444MHZ = 4,  /* VCO 888 MHz: L=0x2E, alpha=0x4000 */
} sm8150_videocc_opp_t;

typedef struct sm8150_videocc_ops {
    void *ctx;
    uint32_t (*gcc_read32)(void *ctx, uint32_t off);
    void (*gcc_write32)(void *ctx, uint32_t off, uint32_t val);
    uint32_t (*videocc_read32)(void *ctx, uint32_t off);
    void (*videocc_write32)(void *ctx, uint32_t off, uint32_t val);
    void (*udelay)(void *ctx, uint32_t us);
} sm8150_videocc_ops_t;

typedef struct sm8150_videocc_state {
    uint32_t gcc_video_ahb;
    uint32_t gcc_video_xo;
    uint32_t gcc_qmip_cvp_ahb;
    uint32_t gcc_qmip_vcodec_ahb;
    uint32_t gcc_video_axic;
    uint32_t gcc_video_axi0;
    uint32_t gcc_video_axi1;
    uint32_t pll_mode;
    uint32_t pll_opmode;
    uint32_t pll_status;
    uint32_t pll_l_val;
    uint32_t pll_alpha_val;
    uint32_t iris_cmd_rcgr;
    uint32_t iris_cfg_rcgr;
    uint32_t venus_gdscr;
    uint32_t vcodec0_gdscr;
    uint32_t vcodec1_gdscr;
    uint32_t mvsc_core_cbcr;
    uint32_t mvs0_core_cbcr;
    uint32_t mvs1_core_cbcr;
    uint32_t iris_ahb_cbcr;
    uint32_t xo_cbcr;
} sm8150_videocc_state_t;

int sm8150_videocc_enable_core(const sm8150_videocc_ops_t *ops);
int sm8150_videocc_enable_core_opp(const sm8150_videocc_ops_t *ops, sm8150_videocc_opp_t opp);
int sm8150_videocc_disable_core(const sm8150_videocc_ops_t *ops);
void sm8150_videocc_dump_state(const sm8150_videocc_ops_t *ops, sm8150_videocc_state_t *out);

#ifdef __cplusplus
}
#endif

#endif /* SM8150_VIDEOCC_H */
