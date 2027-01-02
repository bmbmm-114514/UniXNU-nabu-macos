/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit tests for SM8150 Venus 4.x HFI 4XX Queue Engine (NabuVenusHfi.c). */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../package/NabuVenusHfi.h"

static uint8_t g_dma[NABU_HFI_DMA_TOTAL_BYTES];

typedef struct {
    unsigned clean_calls;
    unsigned inv_calls;
} mock_cache_t;

static void mock_clean(void *ctx, const void *addr, size_t len)
{
    mock_cache_t *c = (mock_cache_t *)ctx;
    assert(addr != NULL && len > 0u);
    c->clean_calls++;
}

static void mock_inv(void *ctx, void *addr, size_t len)
{
    mock_cache_t *c = (mock_cache_t *)ctx;
    assert(addr != NULL && len > 0u);
    c->inv_calls++;
}

static void test_table_layout(void)
{
    nabu_venus_hfi_t hfi;
    mock_cache_t mc = {0, 0};
    nabu_venus_hfi_cache_ops_t cops = {&mc, mock_clean, mock_inv};

    assert(nabu_venus_hfi_init(&hfi, g_dma, NABU_HFI_DMA_IOVA_BASE, sizeof(g_dma), &cops) == NABU_HFI_OK);
    assert(mc.clean_calls == 1u);

    assert(hfi.tbl_hdr->version == 0u);
    assert(hfi.tbl_hdr->size == 192u);
    assert(hfi.tbl_hdr->qhdr0_offset == 24u);
    assert(hfi.tbl_hdr->qhdr_size == 56u);
    assert(hfi.tbl_hdr->num_q == 3u);
    assert(hfi.tbl_hdr->num_active_q == 3u);

    assert(hfi.qhdr[0]->status == 1u);
    assert(hfi.qhdr[0]->start_addr == NABU_HFI_DMA_IOVA_BASE + NABU_HFI_OFFSET_CMD_Q);
    assert(hfi.qhdr[0]->type == (NABU_HFI_IFACEQ_DFLT_QHDR | 0u));
    assert(hfi.qhdr[0]->q_size == NABU_HFI_QUEUE_BYTES / 4u);
    assert(hfi.qhdr[0]->rx_req == 1u);
    assert(hfi.qhdr[0]->tx_req == 0u);

    assert(hfi.qhdr[1]->start_addr == NABU_HFI_DMA_IOVA_BASE + NABU_HFI_OFFSET_MSG_Q);
    assert(hfi.qhdr[1]->type == (NABU_HFI_IFACEQ_DFLT_QHDR | 1u));
    assert(hfi.qhdr[1]->rx_req == 1u);

    assert(hfi.qhdr[2]->start_addr == NABU_HFI_DMA_IOVA_BASE + NABU_HFI_OFFSET_DBG_Q);
    assert(hfi.qhdr[2]->type == (NABU_HFI_IFACEQ_DFLT_QHDR | 2u));
    assert(hfi.qhdr[2]->rx_req == 0u); /* DBG queue must NOT request IRQ */

    assert(hfi.sfr_iova == NABU_HFI_DMA_IOVA_BASE + NABU_HFI_OFFSET_SFR);
    assert(hfi.sfr->buf_size == NABU_HFI_SFR_BYTES);

    /* Reject bad init args */
    assert(nabu_venus_hfi_init(&hfi, g_dma, 0x25800001u, sizeof(g_dma), NULL) == NABU_HFI_ERR_INVAL);
    assert(nabu_venus_hfi_init(&hfi, g_dma, NABU_HFI_DMA_IOVA_BASE, 0x10000u, NULL) == NABU_HFI_ERR_INVAL);
}

static void test_wraparound_and_full(void)
{
    nabu_venus_hfi_t hfi;
    uint32_t pkt_in[64];
    uint32_t pkt_out[64];
    uint32_t rx_req = 0u, tx_req = 0u, out_len = 0u;
    uint32_t qsize;

    assert(nabu_venus_hfi_init(&hfi, g_dma, NABU_HFI_DMA_IOVA_BASE, sizeof(g_dma), NULL) == NABU_HFI_OK);
    qsize = hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->q_size;

    /* Position read_idx and write_idx near end of ring to force wraparound */
    hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->read_idx  = qsize - 5u;
    hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->write_idx = qsize - 5u;

    /* Write a 12-dword (48-byte) packet across the wraparound boundary */
    pkt_in[0] = 48u;
    pkt_in[1] = 0xdeadbeefu;
    for (uint32_t i = 2u; i < 12u; ++i) {
        pkt_in[i] = 0x1000u + i;
    }

    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_MSG_IDX, pkt_in, 48u, &rx_req) == NABU_HFI_OK);
    assert(rx_req == 1u);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->write_idx == 7u); /* (qsize - 5 + 12) - qsize */

    memset(pkt_out, 0, sizeof(pkt_out));
    assert(nabu_venus_hfi_read_queue(&hfi, NABU_HFI_IFACEQ_MSG_IDX, pkt_out, sizeof(pkt_out), &out_len, &tx_req) == NABU_HFI_OK);
    assert(out_len == 48u);
    assert(tx_req == 0u);
    assert(memcmp(pkt_in, pkt_out, 48u) == 0);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->read_idx == 7u);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_MSG_IDX]->rx_req == 1u); /* MSG queue empty -> rx_req=1 */

    /* Reading empty queue returns EMPTY */
    assert(nabu_venus_hfi_read_queue(&hfi, NABU_HFI_IFACEQ_MSG_IDX, pkt_out, sizeof(pkt_out), &out_len, &tx_req) == NABU_HFI_ERR_EMPTY);

    /* Exact boundary wrap: ends right at index 0 */
    hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->read_idx  = qsize - 3u;
    hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->write_idx = qsize - 3u;
    pkt_in[0] = 12u;
    pkt_in[1] = NABU_HFI_CMD_SYS_INIT;
    pkt_in[2] = NABU_HFI_VIDEO_ARCH_OX;
    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_CMD_IDX, pkt_in, 12u, &rx_req) == NABU_HFI_OK);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->write_idx == 0u);

    /* Full queue detection sets tx_req = 1 */
    hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->read_idx  = 10u;
    hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->write_idx = 7u; /* empty_space = 3 dwords */
    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_CMD_IDX, pkt_in, 12u, &rx_req) == NABU_HFI_ERR_FULL);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_CMD_IDX]->tx_req == 1u);
}

static void test_packets_and_sfr(void)
{
    nabu_venus_hfi_t hfi;
    uint8_t buf[256];
    int len;
    uint32_t rx_req = 0u, tx_req = 0u, out_len = 0u;

    assert(nabu_venus_hfi_init(&hfi, g_dma, NABU_HFI_DMA_IOVA_BASE, sizeof(g_dma), NULL) == NABU_HFI_OK);

    /* SYS_INIT builder */
    len = nabu_venus_hfi_build_sys_init(buf, sizeof(buf), NABU_HFI_VIDEO_ARCH_OX);
    assert(len == 12);
    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_CMD_IDX, buf, (uint32_t)len, &rx_req) == NABU_HFI_OK);
    assert(rx_req == 1u);

    /* SYS_GET_PROPERTY(IMAGE_VERSION) builder */
    len = nabu_venus_hfi_build_sys_get_prop(buf, sizeof(buf), NABU_HFI_PROPERTY_SYS_IMAGE_VERSION);
    assert(len == 16);
    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_CMD_IDX, buf, (uint32_t)len, &rx_req) == NABU_HFI_OK);

    /* SYS_INIT_DONE parser */
    uint32_t init_done[6] = {
        24u, NABU_HFI_MSG_SYS_INIT, NABU_HFI_ERR_NONE, 2u, 0x1111u, 0x2222u
    };
    nabu_hfi_sys_init_done_info_t info;
    assert(nabu_venus_hfi_parse_sys_init_done(init_done, sizeof(init_done), &info) == NABU_HFI_OK);
    assert(info.error_type == NABU_HFI_ERR_NONE);
    assert(info.num_properties == 2u);
    assert(info.payload_bytes == 8u);

    /* SYS_PROPERTY_INFO(IMAGE_VERSION) roundtrip through MSG queue */
    memset(buf, 0, sizeof(buf));
    const char *fake_ver = "14:VIDEO.VE.5.4-00060-PROD-1";
    uint32_t prop_pkt_len = 16u + 128u;
    uint32_t prop_hdr[4] = {
        prop_pkt_len, NABU_HFI_MSG_SYS_PROPERTY_INFO, 1u, NABU_HFI_PROPERTY_SYS_IMAGE_VERSION
    };
    memcpy(buf, prop_hdr, sizeof(prop_hdr));
    memcpy(buf + 16u, fake_ver, strlen(fake_ver) + 1u);
    assert(nabu_venus_hfi_write_queue(&hfi, NABU_HFI_IFACEQ_MSG_IDX, buf, prop_pkt_len, &rx_req) == NABU_HFI_OK);

    uint8_t rx_buf[256];
    assert(nabu_venus_hfi_read_queue(&hfi, NABU_HFI_IFACEQ_MSG_IDX, rx_buf, sizeof(rx_buf), &out_len, &tx_req) == NABU_HFI_OK);
    assert(out_len == prop_pkt_len);

    char ver[128];
    assert(nabu_venus_hfi_parse_sys_image_version(rx_buf, out_len, ver, sizeof(ver)) == NABU_HFI_OK);
    assert(strcmp(ver, fake_ver) == 0);

    /* EVENT_NOTIFY(SYS_ERROR) parser + SFR string */
    uint32_t ev_pkt[6] = {
        24u, NABU_HFI_MSG_EVENT_NOTIFY, 0u, NABU_HFI_EVENT_SYS_ERROR, 0x1234u, 0x5678u
    };
    nabu_hfi_event_notify_info_t ev;
    assert(nabu_venus_hfi_parse_event_notify(ev_pkt, sizeof(ev_pkt), &ev) == NABU_HFI_OK);
    assert(ev.event_id == NABU_HFI_EVENT_SYS_ERROR);
    assert(ev.event_data1 == 0x1234u);
    assert(ev.event_data2 == 0x5678u);

    const char *sfr_msg = "VENUS_ASSERT: test fault @ 0xdead";
    memcpy((void *)hfi.sfr->data, sfr_msg, strlen(sfr_msg) + 1u);
    char sfr_out[128];
    assert(nabu_venus_hfi_read_sfr(&hfi, sfr_out, sizeof(sfr_out)) == strlen(sfr_msg));
    assert(strcmp(sfr_out, sfr_msg) == 0);

    /* Corrupt packet in queue is safely dropped */
    uint32_t bad_pkt[2] = { 0x00ffff00u, 0x9999u };
    hfi.qhdr[NABU_HFI_IFACEQ_DBG_IDX]->read_idx = 0u;
    hfi.qhdr[NABU_HFI_IFACEQ_DBG_IDX]->write_idx = 2u;
    memcpy(hfi.qbuf[NABU_HFI_IFACEQ_DBG_IDX], bad_pkt, sizeof(bad_pkt));
    assert(nabu_venus_hfi_read_queue(&hfi, NABU_HFI_IFACEQ_DBG_IDX, rx_buf, sizeof(rx_buf), &out_len, &tx_req) == NABU_HFI_ERR_BADMSG);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_DBG_IDX]->read_idx == 2u);
    assert(hfi.qhdr[NABU_HFI_IFACEQ_DBG_IDX]->rx_req == 0u); /* DBG queue keeps rx_req=0 */
}

int main(void)
{
    test_table_layout();
    test_wraparound_and_full();
    test_packets_and_sfr();
    printf("test_nabu_venus_hfi: ALL PASSED\n");
    return 0;
}
