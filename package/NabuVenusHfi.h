/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Venus 4.x HFI 4XX Queue Engine & Packet Codec.
 *
 * Pure C11, zero kernel dependencies — compiles both into XNU (libNabuPeripherals.a)
 * and into host unit tests (tools/test_nabu_venus_hfi.c).
 *
 * Wire structures and ring semantics match Linux 6.18.39:
 *   - drivers/media/platform/qcom/venus/hfi_venus.c
 *   - drivers/media/platform/qcom/venus/hfi_cmds.h / hfi_cmds.c
 *   - drivers/media/platform/qcom/venus/hfi_msgs.h / hfi_msgs.c
 *   - drivers/media/platform/qcom/venus/hfi_helper.h
 */
#ifndef NABU_VENUS_HFI_H
#define NABU_VENUS_HFI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- HFI 4XX Queue Constants ---- */
#define NABU_HFI_IFACEQ_NUM             3u
#define NABU_HFI_IFACEQ_CMD_IDX         0u
#define NABU_HFI_IFACEQ_MSG_IDX         1u
#define NABU_HFI_IFACEQ_DBG_IDX         2u

#define NABU_HFI_HOST_TO_CTRL_CMD_Q     0u
#define NABU_HFI_CTRL_TO_HOST_MSG_Q     1u
#define NABU_HFI_CTRL_TO_HOST_DBG_Q     2u

#define NABU_HFI_IFACEQ_DFLT_QHDR       0x01010000u
#define NABU_HFI_MAX_PKT_BYTES          (12u * 1024u)

/* Default 1 MiB DMA buffer layout at IOVA 0x25800000 (matches Linux hfi_venus.c SHARED_QSIZE = SZ_1M) */
#define NABU_HFI_DMA_IOVA_BASE          0x25800000u
#define NABU_HFI_DMA_TOTAL_BYTES        (1024u * 1024u) /* 0x100000 = 1 MiB (SHARED_QSIZE) */
#define NABU_HFI_QUEUE_BYTES            (64u * 1024u)   /* 0x10000 = 16384 dwords per queue */
#define NABU_HFI_SFR_BYTES              4096u           /* 0x01000 */

#define NABU_HFI_OFFSET_TABLE           0x00000u
#define NABU_HFI_OFFSET_CMD_Q           0x01000u
#define NABU_HFI_OFFSET_MSG_Q           0x11000u
#define NABU_HFI_OFFSET_DBG_Q           0x21000u
#define NABU_HFI_OFFSET_SFR             0x31000u
#define NABU_HFI_MIN_DMA_BYTES          (NABU_HFI_OFFSET_SFR + NABU_HFI_SFR_BYTES) /* 0x32000 = 200 KiB */

/* ---- HFI Protocol Constants ---- */
#define NABU_HFI_VIDEO_ARCH_OX              0x1u

#define NABU_HFI_CMD_SYS_INIT               0x10001u
#define NABU_HFI_CMD_SYS_PC_PREP            0x10002u
#define NABU_HFI_CMD_SYS_SET_PROPERTY       0x10005u
#define NABU_HFI_CMD_SYS_GET_PROPERTY       0x10006u
#define NABU_HFI_CMD_SYS_PING               0x210002u

#define NABU_HFI_MSG_SYS_INIT               0x20001u
#define NABU_HFI_MSG_SYS_PC_PREP            0x20002u
#define NABU_HFI_MSG_SYS_RELEASE_RESOURCE   0x20003u
#define NABU_HFI_MSG_SYS_DEBUG              0x20004u
#define NABU_HFI_MSG_SYS_IDLE               0x20008u
#define NABU_HFI_MSG_SYS_COV                0x20009u
#define NABU_HFI_MSG_SYS_PROPERTY_INFO      0x2000au
#define NABU_HFI_MSG_EVENT_NOTIFY           0x21001u
#define NABU_HFI_MSG_SYS_PING_ACK           0x220002u

#define NABU_HFI_PROPERTY_SYS_IMAGE_VERSION 0x6u

#define NABU_HFI_ERR_NONE                   0x0u
#define NABU_HFI_EVENT_SYS_ERROR            0x1u
#define NABU_HFI_EVENT_SESSION_ERROR        0x2u

/* ---- API Return Codes ---- */
enum {
    NABU_HFI_OK         =  0,
    NABU_HFI_ERR_INVAL  = -1,
    NABU_HFI_ERR_FULL   = -2,
    NABU_HFI_ERR_EMPTY  = -3,
    NABU_HFI_ERR_BADMSG = -4,
    NABU_HFI_ERR_SMALL  = -5,
};

/* ---- Wire Structures (exact match to Linux hfi_venus.c / hfi_cmds.h / hfi_msgs.h) ---- */
typedef struct {
    uint32_t version;
    uint32_t size;
    uint32_t qhdr0_offset;
    uint32_t qhdr_size;
    uint32_t num_q;
    uint32_t num_active_q;
} nabu_hfi_queue_table_header_t;

typedef struct {
    uint32_t status;
    uint32_t start_addr;
    uint32_t type;
    uint32_t q_size;        /* in dwords */
    uint32_t pkt_size;      /* 0 = variable */
    uint32_t pkt_drop_cnt;
    uint32_t rx_wm;
    uint32_t tx_wm;
    uint32_t rx_req;
    uint32_t tx_req;
    uint32_t rx_irq_status;
    uint32_t tx_irq_status;
    uint32_t read_idx;      /* in dwords */
    uint32_t write_idx;     /* in dwords */
} nabu_hfi_queue_header_t;

#define NABU_HFI_IFACEQ_TABLE_SIZE \
    ((uint32_t)(sizeof(nabu_hfi_queue_table_header_t) + \
                sizeof(nabu_hfi_queue_header_t) * NABU_HFI_IFACEQ_NUM))

typedef struct {
    uint32_t buf_size;
    uint8_t  data[];
} nabu_hfi_sfr_t;

typedef struct {
    uint32_t size;
    uint32_t pkt_type;
} nabu_hfi_pkt_hdr_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t session_id;
} nabu_hfi_session_hdr_pkt_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t arch_type;
} nabu_hfi_sys_init_pkt_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t num_properties;
    uint32_t data;
} nabu_hfi_sys_get_property_pkt_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t error_type;
    uint32_t num_properties;
    uint32_t data[];
} nabu_hfi_msg_sys_init_done_pkt_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t num_properties;
    uint32_t property;
    uint8_t  data[];
} nabu_hfi_msg_sys_property_info_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t event_id;
    uint32_t event_data1;
    uint32_t event_data2;
    uint32_t ext_event_data[];
} nabu_hfi_msg_event_notify_pkt_t;

typedef struct {
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t msg_type;
    uint32_t msg_size;
    uint32_t time_stamp_hi;
    uint32_t time_stamp_lo;
    uint8_t  msg_data[];
} nabu_hfi_msg_sys_debug_pkt_t;

/* ---- Cache Coherency Hooks (optional; NULL for coherent/host tests) ---- */
typedef struct {
    void *ctx;
    void (*clean)(void *ctx, const void *addr, size_t len);
    void (*invalidate)(void *ctx, void *addr, size_t len);
} nabu_venus_hfi_cache_ops_t;

/* ---- HFI Context ---- */
typedef struct {
    uint8_t  *dma_va;
    uint32_t  dma_iova;
    uint32_t  dma_size;
    uint32_t  sfr_iova;
    uint32_t  sfr_size;
    uint32_t  queue_bytes;
    volatile nabu_hfi_queue_table_header_t *tbl_hdr;
    volatile nabu_hfi_queue_header_t       *qhdr[NABU_HFI_IFACEQ_NUM];
    uint8_t                                *qbuf[NABU_HFI_IFACEQ_NUM];
    uint32_t                                qiova[NABU_HFI_IFACEQ_NUM];
    volatile nabu_hfi_sfr_t                *sfr;
    nabu_venus_hfi_cache_ops_t              cache;
} nabu_venus_hfi_t;

/* ---- Parsed Response Summaries ---- */
typedef struct {
    uint32_t error_type;
    uint32_t num_properties;
    uint32_t payload_bytes;
} nabu_hfi_sys_init_done_info_t;

typedef struct {
    uint32_t session_id;
    uint32_t event_id;
    uint32_t event_data1;
    uint32_t event_data2;
} nabu_hfi_event_notify_info_t;

/* Initialize queue table, 3 queue headers, and SFR inside a >= 200 KiB DMA buffer. */
int nabu_venus_hfi_init(nabu_venus_hfi_t *hfi,
                        void *dma_va,
                        uint32_t dma_iova,
                        uint32_t dma_size,
                        const nabu_venus_hfi_cache_ops_t *cache_ops);

/* Push a packet into queue `qidx` (typically NABU_HFI_IFACEQ_CMD_IDX).
 * Sets `*rx_req_out` to 1 if firmware expects a CPU_IC_SOFTINT doorbell. */
int nabu_venus_hfi_write_queue(nabu_venus_hfi_t *hfi,
                               uint32_t qidx,
                               const void *pkt,
                               uint32_t pkt_bytes,
                               uint32_t *rx_req_out);

/* Pop a packet from queue `qidx` (MSG or DBG).
 * Sets `*pkt_bytes_out` to the popped packet size, `*tx_req_out` to 1 if firmware wants a doorbell. */
int nabu_venus_hfi_read_queue(nabu_venus_hfi_t *hfi,
                              uint32_t qidx,
                              void *pkt_buf,
                              uint32_t pkt_buf_cap,
                              uint32_t *pkt_bytes_out,
                              uint32_t *tx_req_out);

/* Packet builders: return packet byte length (> 0) or negative NABU_HFI_ERR_*. */
int nabu_venus_hfi_build_sys_init(void *buf, size_t cap, uint32_t arch_type);
int nabu_venus_hfi_build_sys_get_prop(void *buf, size_t cap, uint32_t property);

/* Response parsers: return NABU_HFI_OK or negative NABU_HFI_ERR_*. */
int nabu_venus_hfi_parse_sys_init_done(const void *pkt,
                                       size_t pkt_len,
                                       nabu_hfi_sys_init_done_info_t *out);

int nabu_venus_hfi_parse_sys_image_version(const void *pkt,
                                           size_t pkt_len,
                                           char *ver_out,
                                           size_t ver_cap);

int nabu_venus_hfi_parse_event_notify(const void *pkt,
                                      size_t pkt_len,
                                      nabu_hfi_event_notify_info_t *out);

/* Extract null-terminated printable SFR crash message into `out` (returns string length). */
size_t nabu_venus_hfi_read_sfr(const nabu_venus_hfi_t *hfi,
                               char *out,
                               size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* NABU_VENUS_HFI_H */
