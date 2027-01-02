/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Venus 4.x HFI 4XX Queue Engine & Packet Codec. */

#include "NabuVenusHfi.h"

#include <string.h>

_Static_assert(sizeof(nabu_hfi_queue_table_header_t) == 24u, "hfi_queue_table_header must be 24B");
_Static_assert(sizeof(nabu_hfi_queue_header_t) == 56u, "hfi_queue_header must be 56B");
_Static_assert(NABU_HFI_IFACEQ_TABLE_SIZE == 192u, "IFACEQ_TABLE_SIZE must be 192B");
_Static_assert(sizeof(nabu_hfi_pkt_hdr_t) == 8u, "hfi_pkt_hdr must be 8B");
_Static_assert(sizeof(nabu_hfi_sys_init_pkt_t) == 12u, "hfi_sys_init_pkt must be 12B");
_Static_assert(sizeof(nabu_hfi_sys_get_property_pkt_t) == 16u, "hfi_sys_get_property_pkt must be 16B");

static inline void hfi_mb(void)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

static inline void hfi_clean(const nabu_venus_hfi_t *hfi, const void *addr, size_t len)
{
    if (hfi && hfi->cache.clean && addr && len) {
        hfi->cache.clean(hfi->cache.ctx, addr, len);
    }
}

static inline void hfi_inv(const nabu_venus_hfi_t *hfi, void *addr, size_t len)
{
    if (hfi && hfi->cache.invalidate && addr && len) {
        hfi->cache.invalidate(hfi->cache.ctx, addr, len);
    }
}

int nabu_venus_hfi_init(nabu_venus_hfi_t *hfi,
                        void *dma_va,
                        uint32_t dma_iova,
                        uint32_t dma_size,
                        const nabu_venus_hfi_cache_ops_t *cache_ops)
{
    static const uint32_t q_offsets[NABU_HFI_IFACEQ_NUM] = {
        NABU_HFI_OFFSET_CMD_Q,
        NABU_HFI_OFFSET_MSG_Q,
        NABU_HFI_OFFSET_DBG_Q,
    };
    static const uint32_t q_ids[NABU_HFI_IFACEQ_NUM] = {
        NABU_HFI_HOST_TO_CTRL_CMD_Q,
        NABU_HFI_CTRL_TO_HOST_MSG_Q,
        NABU_HFI_CTRL_TO_HOST_DBG_Q,
    };
    uint8_t *base;
    uint32_t i;

    if (!hfi || !dma_va || !dma_iova || (dma_iova & 0xfffu) != 0u ||
        dma_size < NABU_HFI_MIN_DMA_BYTES || (dma_size & 0xfffu) != 0u) {
        return NABU_HFI_ERR_INVAL;
    }

    memset(hfi, 0, sizeof(*hfi));
    base = (uint8_t *)dma_va;
    memset(base, 0, dma_size);

    hfi->dma_va      = base;
    hfi->dma_iova    = dma_iova;
    hfi->dma_size    = dma_size;
    hfi->queue_bytes = NABU_HFI_QUEUE_BYTES;
    hfi->sfr_iova    = dma_iova + NABU_HFI_OFFSET_SFR;
    hfi->sfr_size    = NABU_HFI_SFR_BYTES;
    if (cache_ops) {
        hfi->cache = *cache_ops;
    }

    hfi->tbl_hdr = (volatile nabu_hfi_queue_table_header_t *)(base + NABU_HFI_OFFSET_TABLE);
    hfi->tbl_hdr->version      = 0u;
    hfi->tbl_hdr->size         = NABU_HFI_IFACEQ_TABLE_SIZE;
    hfi->tbl_hdr->qhdr0_offset = (uint32_t)sizeof(nabu_hfi_queue_table_header_t);
    hfi->tbl_hdr->qhdr_size    = (uint32_t)sizeof(nabu_hfi_queue_header_t);
    hfi->tbl_hdr->num_q        = NABU_HFI_IFACEQ_NUM;
    hfi->tbl_hdr->num_active_q = NABU_HFI_IFACEQ_NUM;

    for (i = 0u; i < NABU_HFI_IFACEQ_NUM; ++i) {
        volatile nabu_hfi_queue_header_t *qhdr = (volatile nabu_hfi_queue_header_t *)(
            base + NABU_HFI_OFFSET_TABLE + sizeof(nabu_hfi_queue_table_header_t) +
            i * sizeof(nabu_hfi_queue_header_t));

        hfi->qhdr[i]  = qhdr;
        hfi->qbuf[i]  = base + q_offsets[i];
        hfi->qiova[i] = dma_iova + q_offsets[i];

        qhdr->status        = 1u;
        qhdr->start_addr    = hfi->qiova[i];
        qhdr->type          = NABU_HFI_IFACEQ_DFLT_QHDR | q_ids[i];
        qhdr->q_size        = hfi->queue_bytes >> 2;
        qhdr->pkt_size      = 0u;
        qhdr->pkt_drop_cnt  = 0u;
        qhdr->rx_wm         = 1u;
        qhdr->tx_wm         = 1u;
        qhdr->rx_req        = (i == NABU_HFI_IFACEQ_DBG_IDX) ? 0u : 1u;
        qhdr->tx_req        = 0u;
        qhdr->rx_irq_status = 0u;
        qhdr->tx_irq_status = 0u;
        qhdr->read_idx      = 0u;
        qhdr->write_idx     = 0u;
    }

    hfi->sfr = (volatile nabu_hfi_sfr_t *)(base + NABU_HFI_OFFSET_SFR);
    hfi->sfr->buf_size = hfi->sfr_size;

    hfi_mb();
    hfi_clean(hfi, base, dma_size);
    return NABU_HFI_OK;
}

int nabu_venus_hfi_write_queue(nabu_venus_hfi_t *hfi,
                               uint32_t qidx,
                               const void *pkt,
                               uint32_t pkt_bytes,
                               uint32_t *rx_req_out)
{
    volatile nabu_hfi_queue_header_t *qhdr;
    uint8_t *qbuf;
    uint32_t hdr_size = 0u;
    uint32_t dwords, rd_idx, wr_idx, qsize, empty_space, new_wr_idx;

    if (!hfi || qidx >= NABU_HFI_IFACEQ_NUM || !pkt || !rx_req_out) {
        return NABU_HFI_ERR_INVAL;
    }
    if (pkt_bytes < sizeof(nabu_hfi_pkt_hdr_t) || (pkt_bytes & 3u) != 0u ||
        pkt_bytes > NABU_HFI_MAX_PKT_BYTES) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr_size, pkt, sizeof(hdr_size));
    if (hdr_size != pkt_bytes) {
        return NABU_HFI_ERR_INVAL;
    }

    qhdr = hfi->qhdr[qidx];
    qbuf = hfi->qbuf[qidx];
    if (!qhdr || !qbuf) {
        return NABU_HFI_ERR_INVAL;
    }

    dwords = pkt_bytes >> 2;
    hfi_inv(hfi, (void *)(uintptr_t)qhdr, sizeof(*qhdr));
    rd_idx = qhdr->read_idx;
    wr_idx = qhdr->write_idx;
    qsize  = qhdr->q_size;
    hfi_mb();

    if (qsize == 0u || qsize > (hfi->queue_bytes >> 2) ||
        rd_idx >= qsize || wr_idx >= qsize) {
        return NABU_HFI_ERR_INVAL;
    }

    if (wr_idx >= rd_idx) {
        empty_space = qsize - (wr_idx - rd_idx);
    } else {
        empty_space = rd_idx - wr_idx;
    }

    if (empty_space <= dwords) {
        qhdr->tx_req = 1u;
        hfi_mb();
        hfi_clean(hfi, (const void *)(uintptr_t)qhdr, sizeof(*qhdr));
        *rx_req_out = 0u;
        return NABU_HFI_ERR_FULL;
    }

    qhdr->tx_req = 0u;
    hfi_mb();

    new_wr_idx = wr_idx + dwords;
    if (new_wr_idx < qsize) {
        memcpy(qbuf + (wr_idx << 2), pkt, pkt_bytes);
        hfi_clean(hfi, qbuf + (wr_idx << 2), pkt_bytes);
    } else {
        uint32_t tail_bytes;
        uint32_t head_bytes;

        new_wr_idx -= qsize;
        tail_bytes = (dwords - new_wr_idx) << 2;
        head_bytes = new_wr_idx << 2;
        memcpy(qbuf + (wr_idx << 2), pkt, tail_bytes);
        hfi_clean(hfi, qbuf + (wr_idx << 2), tail_bytes);
        if (head_bytes > 0u) {
            memcpy(qbuf, (const uint8_t *)pkt + tail_bytes, head_bytes);
            hfi_clean(hfi, qbuf, head_bytes);
        }
    }

    hfi_mb();
    qhdr->write_idx = new_wr_idx;
    hfi_mb();
    hfi_clean(hfi, (const void *)(uintptr_t)qhdr, sizeof(*qhdr));

    *rx_req_out = qhdr->rx_req ? 1u : 0u;
    return NABU_HFI_OK;
}

int nabu_venus_hfi_read_queue(nabu_venus_hfi_t *hfi,
                              uint32_t qidx,
                              void *pkt_buf,
                              uint32_t pkt_buf_cap,
                              uint32_t *pkt_bytes_out,
                              uint32_t *tx_req_out)
{
    volatile nabu_hfi_queue_header_t *qhdr;
    uint8_t *qbuf;
    uint32_t type, rd_idx, wr_idx, qsize, recv_request;
    uint32_t pkt_size = 0u, dwords, avail, new_rd_idx;
    int ret = NABU_HFI_OK;

    if (!hfi || qidx >= NABU_HFI_IFACEQ_NUM || !pkt_buf ||
        pkt_buf_cap < sizeof(nabu_hfi_pkt_hdr_t) || !pkt_bytes_out || !tx_req_out) {
        return NABU_HFI_ERR_INVAL;
    }

    *pkt_bytes_out = 0u;
    *tx_req_out = 0u;

    qhdr = hfi->qhdr[qidx];
    qbuf = hfi->qbuf[qidx];
    if (!qhdr || !qbuf) {
        return NABU_HFI_ERR_INVAL;
    }

    hfi_inv(hfi, (void *)(uintptr_t)qhdr, sizeof(*qhdr));
    type   = qhdr->type;
    rd_idx = qhdr->read_idx;
    wr_idx = qhdr->write_idx;
    qsize  = qhdr->q_size;
    hfi_mb();

    if (qsize == 0u || qsize > (hfi->queue_bytes >> 2) ||
        rd_idx >= qsize || wr_idx >= qsize) {
        return NABU_HFI_ERR_INVAL;
    }

    recv_request = ((type & 0xffu) == NABU_HFI_CTRL_TO_HOST_MSG_Q) ? 1u : 0u;

    if (rd_idx == wr_idx) {
        qhdr->rx_req = recv_request;
        hfi_mb();
        hfi_clean(hfi, (const void *)(uintptr_t)qhdr, sizeof(*qhdr));
        return NABU_HFI_ERR_EMPTY;
    }

    hfi_inv(hfi, qbuf + (rd_idx << 2), sizeof(uint32_t));
    memcpy(&pkt_size, qbuf + (rd_idx << 2), sizeof(pkt_size));

    if (pkt_size < sizeof(nabu_hfi_pkt_hdr_t) || (pkt_size & 3u) != 0u) {
        /* Corrupt packet length: drop queue to write_idx like Linux hfi_venus.c */
        new_rd_idx = wr_idx;
        ret = NABU_HFI_ERR_BADMSG;
    } else {
        dwords = pkt_size >> 2;
        avail = (wr_idx >= rd_idx) ? (wr_idx - rd_idx) : (qsize - rd_idx + wr_idx);

        if (pkt_size > NABU_HFI_MAX_PKT_BYTES || dwords > avail) {
            new_rd_idx = wr_idx;
            ret = NABU_HFI_ERR_BADMSG;
        } else if (pkt_size > pkt_buf_cap) {
            return NABU_HFI_ERR_SMALL;
        } else {
            new_rd_idx = rd_idx + dwords;
            if (new_rd_idx < qsize) {
                hfi_inv(hfi, qbuf + (rd_idx << 2), pkt_size);
                memcpy(pkt_buf, qbuf + (rd_idx << 2), pkt_size);
            } else {
                uint32_t tail_bytes;
                uint32_t head_bytes;

                new_rd_idx -= qsize;
                tail_bytes = (dwords - new_rd_idx) << 2;
                head_bytes = new_rd_idx << 2;
                hfi_inv(hfi, qbuf + (rd_idx << 2), tail_bytes);
                memcpy(pkt_buf, qbuf + (rd_idx << 2), tail_bytes);
                if (head_bytes > 0u) {
                    hfi_inv(hfi, qbuf, head_bytes);
                    memcpy((uint8_t *)pkt_buf + tail_bytes, qbuf, head_bytes);
                }
            }
            *pkt_bytes_out = pkt_size;
        }
    }

    hfi_mb();
    qhdr->read_idx = new_rd_idx;
    hfi_mb();
    hfi_clean(hfi, (const void *)(uintptr_t)qhdr, sizeof(*qhdr));

    hfi_inv(hfi, (void *)(uintptr_t)qhdr, sizeof(*qhdr));
    rd_idx = qhdr->read_idx;
    wr_idx = qhdr->write_idx;
    hfi_mb();

    qhdr->rx_req = (rd_idx != wr_idx) ? 0u : recv_request;
    *tx_req_out  = qhdr->tx_req ? 1u : 0u;
    hfi_mb();
    hfi_clean(hfi, (const void *)(uintptr_t)qhdr, sizeof(*qhdr));

    return ret;
}

int nabu_venus_hfi_build_sys_init(void *buf, size_t cap, uint32_t arch_type)
{
    nabu_hfi_sys_init_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    pkt.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.hdr.pkt_type = NABU_HFI_CMD_SYS_INIT;
    pkt.arch_type    = arch_type;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_hfi_build_sys_get_prop(void *buf, size_t cap, uint32_t property)
{
    nabu_hfi_sys_get_property_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    pkt.hdr.size       = (uint32_t)sizeof(pkt);
    pkt.hdr.pkt_type   = NABU_HFI_CMD_SYS_GET_PROPERTY;
    pkt.num_properties = 1u;
    pkt.data           = property;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_hfi_parse_sys_init_done(const void *pkt,
                                       size_t pkt_len,
                                       nabu_hfi_sys_init_done_info_t *out)
{
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t err_type = 0u, num_props = 0u;
    const uint8_t *b = (const uint8_t *)pkt;

    if (!pkt || !out || pkt_len < sizeof(nabu_hfi_msg_sys_init_done_pkt_t)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.pkt_type != NABU_HFI_MSG_SYS_INIT ||
        hdr.size < sizeof(nabu_hfi_msg_sys_init_done_pkt_t) ||
        hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    memcpy(&err_type,  b + 8u,  sizeof(err_type));
    memcpy(&num_props, b + 12u, sizeof(num_props));

    out->error_type     = err_type;
    out->num_properties = num_props;
    out->payload_bytes  = hdr.size - (uint32_t)sizeof(nabu_hfi_msg_sys_init_done_pkt_t);
    return NABU_HFI_OK;
}

int nabu_venus_hfi_parse_sys_image_version(const void *pkt,
                                           size_t pkt_len,
                                           char *ver_out,
                                           size_t ver_cap)
{
    nabu_hfi_pkt_hdr_t hdr;
    uint32_t num_props = 0u, prop = 0u;
    const uint8_t *b = (const uint8_t *)pkt;
    size_t data_len, copy_len, i;

    if (!pkt || !ver_out || ver_cap < 2u ||
        pkt_len < sizeof(nabu_hfi_msg_sys_property_info_pkt_t)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.pkt_type != NABU_HFI_MSG_SYS_PROPERTY_INFO ||
        hdr.size <= sizeof(nabu_hfi_msg_sys_property_info_pkt_t) ||
        hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    memcpy(&num_props, b + 8u,  sizeof(num_props));
    memcpy(&prop,      b + 12u, sizeof(prop));
    if (num_props == 0u || prop != NABU_HFI_PROPERTY_SYS_IMAGE_VERSION) {
        return NABU_HFI_ERR_BADMSG;
    }

    data_len = (size_t)hdr.size - sizeof(nabu_hfi_msg_sys_property_info_pkt_t);
    copy_len = data_len < (ver_cap - 1u) ? data_len : (ver_cap - 1u);
    for (i = 0u; i < copy_len; ++i) {
        const uint8_t c = b[sizeof(nabu_hfi_msg_sys_property_info_pkt_t) + i];
        if (c == 0u) {
            break;
        }
        ver_out[i] = (c >= 0x20u && c < 0x7fu) ? (char)c : '.';
    }
    ver_out[i] = '\0';
    return (i > 0u) ? NABU_HFI_OK : NABU_HFI_ERR_BADMSG;
}

int nabu_venus_hfi_parse_event_notify(const void *pkt,
                                      size_t pkt_len,
                                      nabu_hfi_event_notify_info_t *out)
{
    nabu_hfi_pkt_hdr_t hdr;
    const uint8_t *b = (const uint8_t *)pkt;

    if (!pkt || !out || pkt_len < sizeof(nabu_hfi_msg_event_notify_pkt_t)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.pkt_type != NABU_HFI_MSG_EVENT_NOTIFY ||
        hdr.size < sizeof(nabu_hfi_msg_event_notify_pkt_t) ||
        hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    memcpy(&out->session_id,  b + 8u,  sizeof(uint32_t));
    memcpy(&out->event_id,    b + 12u, sizeof(uint32_t));
    memcpy(&out->event_data1, b + 16u, sizeof(uint32_t));
    memcpy(&out->event_data2, b + 20u, sizeof(uint32_t));
    return NABU_HFI_OK;
}

size_t nabu_venus_hfi_read_sfr(const nabu_venus_hfi_t *hfi,
                               char *out,
                               size_t out_cap)
{
    uint32_t buf_size, max_data;
    size_t copy_len, i;

    if (!out || out_cap == 0u) {
        return 0u;
    }
    out[0] = '\0';
    if (!hfi || !hfi->sfr || hfi->sfr_size <= sizeof(uint32_t)) {
        return 0u;
    }

    hfi_inv(hfi, (void *)(uintptr_t)hfi->sfr, hfi->sfr_size);
    hfi_mb();
    buf_size = hfi->sfr->buf_size;
    if (buf_size <= sizeof(uint32_t)) {
        return 0u;
    }
    max_data = hfi->sfr_size - (uint32_t)sizeof(uint32_t);
    if (buf_size - (uint32_t)sizeof(uint32_t) < max_data) {
        max_data = buf_size - (uint32_t)sizeof(uint32_t);
    }

    copy_len = ((size_t)max_data < (out_cap - 1u)) ? (size_t)max_data : (out_cap - 1u);
    for (i = 0u; i < copy_len; ++i) {
        const uint8_t c = hfi->sfr->data[i];
        if (c == 0u) {
            break;
        }
        out[i] = (c >= 0x20u && c < 0x7fu) ? (char)c : ' ';
    }
    out[i] = '\0';
    return i;
}
