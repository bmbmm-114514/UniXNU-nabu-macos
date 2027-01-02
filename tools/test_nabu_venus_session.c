/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit test for SM8150 Venus 4.x HFI 4XX Session Packet Codec. */

#include "../package/NabuVenusSession.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t rd32(const uint8_t *p, size_t off)
{
    uint32_t v = 0;
    memcpy(&v, p + off, 4u);
    return v;
}

static void test_command_builders(void)
{
    uint8_t buf[128];
    int n;

    /* SESSION_INIT */
    n = nabu_venus_build_session_init(buf, sizeof(buf), 0x1234u,
                                      NABU_HFI_SESSION_TYPE_DEC, NABU_HFI_VIDEO_CODEC_H264);
    assert(n == 20);
    assert(rd32(buf, 0) == 20u);
    assert(rd32(buf, 4) == NABU_HFI_CMD_SYS_SESSION_INIT);
    assert(rd32(buf, 8) == 0x1234u);
    assert(rd32(buf, 12) == NABU_HFI_SESSION_TYPE_DEC);
    assert(rd32(buf, 16) == NABU_HFI_VIDEO_CODEC_H264);

    /* Simple commands */
    n = nabu_venus_build_session_cmd(buf, sizeof(buf), NABU_HFI_CMD_SESSION_LOAD_RESOURCES, 0x1234u);
    assert(n == 12);
    assert(rd32(buf, 4) == NABU_HFI_CMD_SESSION_LOAD_RESOURCES);
    n = nabu_venus_build_session_cmd(buf, sizeof(buf), NABU_HFI_CMD_SESSION_CONTINUE, 0x1234u);
    assert(n == 12);
    assert(rd32(buf, 4) == NABU_HFI_CMD_SESSION_CONTINUE);

    /* FLUSH */
    n = nabu_venus_build_session_flush(buf, sizeof(buf), 0x1234u, NABU_HFI_FLUSH_ALL);
    assert(n == 16);
    assert(rd32(buf, 12) == NABU_HFI_FLUSH_ALL);
    assert(nabu_venus_build_session_flush(buf, sizeof(buf), 0x1234u, 0xdeadbeefu) == NABU_HFI_ERR_INVAL);

    /* GET_PROPERTY */
    n = nabu_venus_build_session_get_prop(buf, sizeof(buf), 0x1234u,
                                          NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS);
    assert(n == 20);
    assert(rd32(buf, 12) == 1u);
    assert(rd32(buf, 16) == NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS);

    /* Properties */
    n = nabu_venus_build_prop_uncomp_fmt(buf, sizeof(buf), 0x1234u,
                                         NABU_HFI_BUFFER_OUTPUT2, NABU_HFI_COLOR_FORMAT_NV12);
    assert(n == 28);
    assert(rd32(buf, 16) == NABU_HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT);
    assert(rd32(buf, 20) == NABU_HFI_BUFFER_OUTPUT2);
    assert(rd32(buf, 24) == NABU_HFI_COLOR_FORMAT_NV12);

    n = nabu_venus_build_prop_frame_size(buf, sizeof(buf), 0x1234u,
                                         NABU_HFI_BUFFER_OUTPUT2, 1920u, 1080u);
    assert(n == 32);
    assert(rd32(buf, 24) == 1920u && rd32(buf, 28) == 1080u);

    /* 4XX BUFFER_COUNT_ACTUAL has 3 payload words (type, count_actual, count_min_host) */
    n = nabu_venus_build_prop_buf_count_4xx(buf, sizeof(buf), 0x1234u,
                                            NABU_HFI_BUFFER_OUTPUT2, 12u, 12u);
    assert(n == 32);
    assert(rd32(buf, 20) == NABU_HFI_BUFFER_OUTPUT2);
    assert(rd32(buf, 24) == 12u && rd32(buf, 28) == 12u);

    n = nabu_venus_build_prop_buf_size(buf, sizeof(buf), 0x1234u,
                                       NABU_HFI_BUFFER_OUTPUT2, 3133440u);
    assert(n == 28);
    assert(rd32(buf, 24) == 3133440u);

    n = nabu_venus_build_prop_work_mode(buf, sizeof(buf), 0x1234u, NABU_HFI_VIDC_WORK_MODE_2);
    assert(n == 24);
    assert(rd32(buf, 20) == NABU_HFI_VIDC_WORK_MODE_2);

    n = nabu_venus_build_prop_core_usage(buf, sizeof(buf), 0x1234u, NABU_HFI_VIDC_CORE_ID_1);
    assert(n == 24);
    assert(rd32(buf, 20) == NABU_HFI_VIDC_CORE_ID_1);

    n = nabu_venus_build_prop_multi_stream_4xx(buf, sizeof(buf), 0x1234u, NABU_HFI_BUFFER_OUTPUT2, 1u);
    assert(n == 28);
    assert(rd32(buf, 20) == NABU_HFI_BUFFER_OUTPUT2 && rd32(buf, 24) == 1u);

    n = nabu_venus_build_prop_output_order(buf, sizeof(buf), 0x1234u, NABU_HFI_OUTPUT_ORDER_DECODE);
    assert(n == 24);
    assert(rd32(buf, 20) == NABU_HFI_OUTPUT_ORDER_DECODE);

    /* Internal buffer set/release */
    n = nabu_venus_build_session_set_buffer(buf, sizeof(buf), 0x1234u,
                                            NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX, 65536u, 0x26000000u);
    assert(n == 36);
    assert(rd32(buf, 12) == NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX);
    assert(rd32(buf, 16) == 65536u);
    assert(rd32(buf, 28) == 1u);
    assert(rd32(buf, 32) == 0x26000000u);

    n = nabu_venus_build_session_release_buffer(buf, sizeof(buf), 0x1234u,
                                                NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX, 65536u, 0x26000000u, 1u);
    assert(n == 36);
    assert(rd32(buf, 24) == 1u); /* response_req */
    assert(rd32(buf, 32) == 0x26000000u);

    /* ETB & FTB */
    n = nabu_venus_build_session_etb(buf, sizeof(buf), 0x1234u, 0x27000000u,
                                     2097152u, 4096u, 0u, NABU_HFI_BUFFERFLAG_SYNCFRAME,
                                     0x0000000200000005ULL, 7u);
    assert(n == 60);
    assert(rd32(buf, 12) == 2u); /* ts_hi */
    assert(rd32(buf, 16) == 5u); /* ts_lo */
    assert(rd32(buf, 20) == NABU_HFI_BUFFERFLAG_SYNCFRAME);
    assert(rd32(buf, 44) == 7u); /* input_tag */
    assert(rd32(buf, 48) == 0x27000000u);

    n = nabu_venus_build_session_ftb(buf, sizeof(buf), 0x1234u, 1u, 0x28000000u, 3145728u, 3u);
    assert(n == 44);
    assert(rd32(buf, 12) == 1u); /* stream_id = OUTPUT2 */
    assert(rd32(buf, 28) == 3u); /* output_tag */
    assert(rd32(buf, 32) == 0x28000000u);
}

static void test_response_and_event_parsers(void)
{
    /* 1. SESSION_DONE + FLUSH_DONE */
    {
        nabu_hfi_msg_session_flush_done_pkt_t pkt;
        nabu_hfi_session_resp_t out;
        pkt.shdr.hdr.size     = sizeof(pkt);
        pkt.shdr.hdr.pkt_type = NABU_HFI_MSG_SESSION_FLUSH;
        pkt.shdr.session_id   = 0x42u;
        pkt.error_type        = NABU_HFI_ERR_NONE;
        pkt.flush_type        = NABU_HFI_FLUSH_OUTPUT;
        assert(nabu_venus_parse_session_done(&pkt, sizeof(pkt), &out) == NABU_HFI_OK);
        assert(out.session_id == 0x42u && out.error_type == 0u && out.flush_type == NABU_HFI_FLUSH_OUTPUT);
    }

    /* 2. EBD */
    {
        nabu_hfi_msg_session_ebd_pkt_t pkt;
        nabu_hfi_ebd_info_t out;
        memset(&pkt, 0, sizeof(pkt));
        pkt.shdr.hdr.size     = sizeof(pkt);
        pkt.shdr.hdr.pkt_type = NABU_HFI_MSG_SESSION_EMPTY_BUFFER;
        pkt.shdr.session_id   = 0x42u;
        pkt.filled_len        = 1024u;
        pkt.input_tag         = 2u;
        pkt.packet_buffer     = 0x27000000u;
        assert(nabu_venus_parse_session_ebd(&pkt, sizeof(pkt), &out) == NABU_HFI_OK);
        assert(out.input_tag == 2u && out.filled_len == 1024u && out.packet_buffer == 0x27000000u);
    }

    /* 3. FBD */
    {
        nabu_hfi_msg_session_fbd_uncomp_pkt_t pkt;
        nabu_hfi_fbd_info_t out;
        memset(&pkt, 0, sizeof(pkt));
        pkt.shdr.hdr.size     = sizeof(pkt);
        pkt.shdr.hdr.pkt_type = NABU_HFI_MSG_SESSION_FILL_BUFFER;
        pkt.shdr.session_id   = 0x42u;
        pkt.stream_id         = 1u;
        pkt.time_stamp_hi     = 1u;
        pkt.time_stamp_lo     = 0x100u;
        pkt.flags             = NABU_HFI_BUFFERFLAG_EOS;
        pkt.filled_len        = 3133440u;
        pkt.frame_width       = 1920u;
        pkt.frame_height      = 1080u;
        pkt.output_tag        = 5u;
        pkt.picture_type      = NABU_HFI_PICTURE_IDR;
        pkt.packet_buffer     = 0x28000000u;
        assert(nabu_venus_parse_session_fbd(&pkt, sizeof(pkt), &out) == NABU_HFI_OK);
        assert(out.stream_id == 1u && out.output_tag == 5u && out.filled_len == 3133440u);
        assert(out.timestamp_us == 0x0000000100000100ULL && out.picture_type == NABU_HFI_PICTURE_IDR);
    }

    /* 4. BUFFER_REQUIREMENTS (4XX field swap verification) */
    {
        uint8_t raw[sizeof(nabu_hfi_msg_session_prop_info_hdr_t) + 2u * sizeof(nabu_hfi_buffer_requirements_t)];
        nabu_hfi_msg_session_prop_info_hdr_t hdr;
        nabu_hfi_buffer_requirements_t reqs[2];
        nabu_hfi_bufreqs_info_t out;
        memset(reqs, 0, sizeof(reqs));
        hdr.shdr.hdr.size     = sizeof(raw);
        hdr.shdr.hdr.pkt_type = NABU_HFI_MSG_SESSION_PROPERTY_INFO;
        hdr.shdr.session_id   = 0x42u;
        hdr.num_properties    = 1u;
        hdr.property          = NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS;
        reqs[0].type          = NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX;
        reqs[0].size          = 131072u;
        reqs[0].hold_count    = 1u; /* 4XX count_min */
        reqs[0].count_actual  = 1u;
        reqs[1].type          = NABU_HFI_BUFFER_OUTPUT;
        reqs[1].size          = 3500000u;
        reqs[1].hold_count    = 8u; /* 4XX count_min */
        reqs[1].count_min     = 8u; /* 4XX count_min_host */
        reqs[1].count_actual  = 10u;
        memcpy(raw, &hdr, sizeof(hdr));
        memcpy(raw + sizeof(hdr), reqs, sizeof(reqs));
        assert(nabu_venus_parse_session_bufreqs(raw, sizeof(raw), &out) == NABU_HFI_OK);
        assert(out.count == 2u);
        assert(out.req[0].type == NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX && out.req[0].size == 131072u);
        assert(nabu_hfi_bufreq_count_min_4xx(&out.req[1]) == 8u);
        assert(nabu_hfi_bufreq_count_min_host_4xx(&out.req[1]) == 8u);
    }

    /* 5. SEQ_CHANGED event with FRAME_SIZE + CROP + DPB_COUNTS + BITDEPTH */
    {
        uint32_t words[32];
        size_t w = 0;
        nabu_hfi_session_event_t ev;

        words[w++] = 0u; /* size patched below */
        words[w++] = NABU_HFI_MSG_EVENT_NOTIFY;
        words[w++] = 0x42u;
        words[w++] = NABU_HFI_EVENT_SESSION_SEQUENCE_CHANGED;
        words[w++] = NABU_HFI_EVENT_DATA_SEQ_CHANGED_INSUFFICIENT;
        words[w++] = 4u; /* 4 properties */

        /* 1. FRAME_SIZE */
        words[w++] = NABU_HFI_PROPERTY_PARAM_FRAME_SIZE;
        words[w++] = NABU_HFI_BUFFER_OUTPUT;
        words[w++] = 1920u;
        words[w++] = 1088u;
        /* 2. INPUT_CROP */
        words[w++] = NABU_HFI_INDEX_EXTRADATA_INPUT_CROP;
        words[w++] = 28u; words[w++] = 1u; words[w++] = 0u;
        words[w++] = 0u; words[w++] = 0u; words[w++] = 1920u; words[w++] = 1080u;
        /* 3. DPB_COUNTS */
        words[w++] = NABU_HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS;
        words[w++] = 16u; words[w++] = 4u; words[w++] = 6u; words[w++] = 2u; words[w++] = 9u;
        /* 4. PIXEL_BITDEPTH */
        words[w++] = NABU_HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH;
        words[w++] = NABU_HFI_BUFFER_OUTPUT;
        words[w++] = NABU_HFI_VIDC_BITDEPTH_8;

        words[0] = (uint32_t)(w * sizeof(uint32_t));
        assert(nabu_venus_parse_session_event(words, w * sizeof(uint32_t), &ev) == NABU_HFI_OK);
        assert(ev.event_id == NABU_HFI_EVENT_SESSION_SEQUENCE_CHANGED);
        assert(ev.event_data1 == NABU_HFI_EVENT_DATA_SEQ_CHANGED_INSUFFICIENT);
        assert(ev.width == 1920u && ev.height == 1088u);
        assert(ev.crop_width == 1920u && ev.crop_height == 1080u);
        assert(ev.buf_count == 9u && ev.bit_depth == NABU_HFI_VIDC_BITDEPTH_8);
    }
}

static void test_frame_sizes(void)
{
    /* 1920x1080 NV12: y_stride=1920, y_sclines=1088, uv_sclines=544 */
    const uint32_t nv12_1080p = nabu_venus_framesz_nv12(1920u, 1080u);
    assert(nv12_1080p == 1920u * 1088u + 1920u * 544u + 4096u + 8192u);
    assert((nv12_1080p & 4095u) == 0u);

    const uint32_t ubwc_1080p = nabu_venus_framesz_nv12_ubwc(1920u, 1080u);
    assert(ubwc_1080p > nv12_1080p);
    assert((ubwc_1080p & 4095u) == 0u);

    const uint32_t comp_4k = nabu_venus_framesz_compressed(3840u, 2160u);
    assert(comp_4k >= 2u * 1024u * 1024u && (comp_4k & 4095u) == 0u);
}

int main(void)
{
    test_command_builders();
    test_response_and_event_parsers();
    test_frame_sizes();
    printf("test_nabu_venus_session: ALL TESTS PASSED\n");
    return 0;
}
