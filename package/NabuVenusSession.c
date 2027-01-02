/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Venus 4.x HFI 4XX Session Packet Codec & Buffer Size Helpers. */

#include "NabuVenusSession.h"

#include <string.h>

/* Wire struct size assertions matching Linux 6.18.39 hfi_cmds.h / hfi_msgs.h / hfi_helper.h */
_Static_assert(sizeof(nabu_hfi_session_hdr_pkt_t) == 12u, "hfi_session_hdr_pkt must be 12B");
_Static_assert(sizeof(nabu_hfi_session_init_pkt_t) == 20u, "hfi_session_init_pkt must be 20B");
_Static_assert(sizeof(nabu_hfi_session_simple_pkt_t) == 12u, "hfi_session_simple_pkt must be 12B");
_Static_assert(sizeof(nabu_hfi_session_flush_pkt_t) == 16u, "hfi_session_flush_pkt must be 16B");
_Static_assert(sizeof(nabu_hfi_session_get_property_pkt_t) == 20u, "hfi_session_get_property_pkt must be 20B");
_Static_assert(sizeof(nabu_hfi_session_set_property_hdr_t) == 20u, "hfi_session_set_property_hdr must be 20B");
_Static_assert(sizeof(nabu_hfi_session_set_buffers_hdr_t) == 32u, "hfi_session_set_buffers_pkt hdr must be 32B");
_Static_assert(sizeof(nabu_hfi_session_release_buffers_hdr_t) == 32u, "hfi_session_release_buffer_pkt hdr must be 32B");
_Static_assert(sizeof(nabu_hfi_session_etb_compressed_pkt_t) == 60u, "hfi_session_empty_buffer_compressed_pkt must be 60B");
_Static_assert(sizeof(nabu_hfi_session_ftb_pkt_t) == 44u, "hfi_session_fill_buffer_pkt must be 44B");
_Static_assert(sizeof(nabu_hfi_buffer_requirements_t) == 32u, "hfi_buffer_requirements must be 32B");
_Static_assert(sizeof(nabu_hfi_msg_session_done_pkt_t) == 16u, "hfi_msg_session_done_pkt must be 16B");
_Static_assert(sizeof(nabu_hfi_msg_session_flush_done_pkt_t) == 20u, "hfi_msg_session_flush_done_pkt must be 20B");
_Static_assert(sizeof(nabu_hfi_msg_session_ebd_pkt_t) == 36u, "hfi_msg_session_empty_buffer_done_pkt must be 36B");
_Static_assert(sizeof(nabu_hfi_msg_session_fbd_uncomp_pkt_t) == 100u, "hfi_msg_session_fbd_uncompressed_plane0_pkt must be 100B");
_Static_assert(sizeof(nabu_hfi_msg_session_prop_info_hdr_t) == 20u, "hfi_msg_session_property_info_pkt hdr must be 20B");

static inline uint32_t align_up_u32(uint32_t v, uint32_t a)
{
    return (v + a - 1u) & ~(a - 1u);
}

static inline uint32_t div_round_up_u32(uint32_t n, uint32_t d)
{
    return (n + d - 1u) / d;
}

static int write_prop_u32s(void *buf, size_t cap, uint32_t session_id,
                           uint32_t prop_id, const uint32_t *words, size_t word_count)
{
    const size_t total = sizeof(nabu_hfi_session_set_property_hdr_t) + word_count * sizeof(uint32_t);
    nabu_hfi_session_set_property_hdr_t hdr;
    uint8_t *out = (uint8_t *)buf;

    if (!buf || cap < total) {
        return NABU_HFI_ERR_SMALL;
    }
    hdr.shdr.hdr.size     = (uint32_t)total;
    hdr.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_SET_PROPERTY;
    hdr.shdr.session_id   = session_id;
    hdr.num_properties    = 1u;
    hdr.property          = prop_id;
    memcpy(out, &hdr, sizeof(hdr));
    if (word_count > 0u) {
        memcpy(out + sizeof(hdr), words, word_count * sizeof(uint32_t));
    }
    return (int)total;
}

int nabu_venus_build_session_init(void *buf, size_t cap, uint32_t session_id,
                                  uint32_t domain, uint32_t codec)
{
    nabu_hfi_session_init_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = NABU_HFI_CMD_SYS_SESSION_INIT;
    pkt.shdr.session_id   = session_id;
    pkt.session_domain    = domain;
    pkt.session_codec     = codec;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_build_session_cmd(void *buf, size_t cap, uint32_t pkt_type, uint32_t session_id)
{
    nabu_hfi_session_simple_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = pkt_type;
    pkt.shdr.session_id   = session_id;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_build_session_flush(void *buf, size_t cap, uint32_t session_id, uint32_t flush_type)
{
    nabu_hfi_session_flush_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    switch (flush_type) {
    case NABU_HFI_FLUSH_INPUT:
    case NABU_HFI_FLUSH_OUTPUT:
    case NABU_HFI_FLUSH_OUTPUT2:
    case NABU_HFI_FLUSH_ALL:
        break;
    default:
        return NABU_HFI_ERR_INVAL;
    }
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_FLUSH;
    pkt.shdr.session_id   = session_id;
    pkt.flush_type        = flush_type;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_build_session_get_prop(void *buf, size_t cap, uint32_t session_id, uint32_t prop_id)
{
    nabu_hfi_session_get_property_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_GET_PROPERTY;
    pkt.shdr.session_id   = session_id;
    pkt.num_properties    = 1u;
    pkt.data              = prop_id;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_build_prop_uncomp_fmt(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t buffer_type, uint32_t color_format)
{
    const uint32_t words[2] = { buffer_type, color_format };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT, words, 2u);
}

int nabu_venus_build_prop_frame_size(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t buffer_type, uint32_t width, uint32_t height)
{
    const uint32_t words[3] = { buffer_type, width, height };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_FRAME_SIZE, words, 3u);
}

int nabu_venus_build_prop_buf_count_4xx(void *buf, size_t cap, uint32_t session_id,
                                        uint32_t buffer_type, uint32_t count_actual,
                                        uint32_t count_min_host)
{
    const uint32_t words[3] = { buffer_type, count_actual, count_min_host };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL, words, 3u);
}

int nabu_venus_build_prop_buf_size(void *buf, size_t cap, uint32_t session_id,
                                   uint32_t buffer_type, uint32_t size)
{
    const uint32_t words[2] = { buffer_type, size };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL, words, 2u);
}

int nabu_venus_build_prop_work_mode(void *buf, size_t cap, uint32_t session_id,
                                    uint32_t work_mode)
{
    const uint32_t words[1] = { work_mode };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_WORK_MODE, words, 1u);
}

int nabu_venus_build_prop_core_usage(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t core_mask)
{
    const uint32_t words[1] = { core_mask };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE, words, 1u);
}

int nabu_venus_build_prop_multi_stream_4xx(void *buf, size_t cap, uint32_t session_id,
                                           uint32_t buffer_type, uint32_t enable)
{
    /* HFI 3XX/4XX uses struct hfi_multi_stream_3x { buffer_type, enable } */
    const uint32_t words[2] = { buffer_type, enable };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM, words, 2u);
}

int nabu_venus_build_prop_output_order(void *buf, size_t cap, uint32_t session_id,
                                       uint32_t order)
{
    const uint32_t words[1] = { order };
    if (order != NABU_HFI_OUTPUT_ORDER_DISPLAY && order != NABU_HFI_OUTPUT_ORDER_DECODE) {
        return NABU_HFI_ERR_INVAL;
    }
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER, words, 1u);
}

int nabu_venus_build_prop_conceal_color_4xx(void *buf, size_t cap, uint32_t session_id,
                                            uint32_t color_8bit, uint32_t color_10bit)
{
    const uint32_t words[2] = { color_8bit, color_10bit };
    return write_prop_u32s(buf, cap, session_id,
                           NABU_HFI_PROPERTY_PARAM_VDEC_CONCEAL_COLOR, words, 2u);
}

int nabu_venus_build_session_set_buffer(void *buf, size_t cap, uint32_t session_id,
                                        uint32_t buffer_type, uint32_t buffer_size,
                                        uint32_t device_addr)
{
    const int is_out = (buffer_type == NABU_HFI_BUFFER_OUTPUT || buffer_type == NABU_HFI_BUFFER_OUTPUT2);
    const size_t info_bytes = is_out ? 8u : 4u;
    const size_t total = sizeof(nabu_hfi_session_set_buffers_hdr_t) + info_bytes;
    nabu_hfi_session_set_buffers_hdr_t hdr;
    uint8_t *out = (uint8_t *)buf;

    if (!buf || cap < total) {
        return NABU_HFI_ERR_SMALL;
    }
    hdr.shdr.hdr.size     = (uint32_t)total;
    hdr.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_SET_BUFFERS;
    hdr.shdr.session_id   = session_id;
    hdr.buffer_type       = buffer_type;
    hdr.buffer_size       = buffer_size;
    hdr.extradata_size    = 0u;
    hdr.min_buffer_size   = buffer_size;
    hdr.num_buffers       = 1u;

    memcpy(out, &hdr, sizeof(hdr));
    memcpy(out + sizeof(hdr), &device_addr, 4u);
    if (is_out) {
        const uint32_t zero = 0u;
        memcpy(out + sizeof(hdr) + 4u, &zero, 4u);
    }
    return (int)total;
}

int nabu_venus_build_session_release_buffer(void *buf, size_t cap, uint32_t session_id,
                                            uint32_t buffer_type, uint32_t buffer_size,
                                            uint32_t device_addr, uint32_t response_req)
{
    const int is_out = (buffer_type == NABU_HFI_BUFFER_OUTPUT || buffer_type == NABU_HFI_BUFFER_OUTPUT2);
    const size_t info_bytes = is_out ? 8u : 4u;
    const size_t total = sizeof(nabu_hfi_session_release_buffers_hdr_t) + info_bytes;
    nabu_hfi_session_release_buffers_hdr_t hdr;
    uint8_t *out = (uint8_t *)buf;

    if (!buf || cap < total) {
        return NABU_HFI_ERR_SMALL;
    }
    hdr.shdr.hdr.size     = (uint32_t)total;
    hdr.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_RELEASE_BUFFERS;
    hdr.shdr.session_id   = session_id;
    hdr.buffer_type       = buffer_type;
    hdr.buffer_size       = buffer_size;
    hdr.extradata_size    = 0u;
    hdr.response_req      = response_req;
    hdr.num_buffers       = 1u;

    memcpy(out, &hdr, sizeof(hdr));
    memcpy(out + sizeof(hdr), &device_addr, 4u);
    if (is_out) {
        const uint32_t zero = 0u;
        memcpy(out + sizeof(hdr) + 4u, &zero, 4u);
    }
    return (int)total;
}

int nabu_venus_build_session_etb(void *buf, size_t cap, uint32_t session_id,
                                 uint32_t device_addr, uint32_t alloc_len,
                                 uint32_t filled_len, uint32_t offset,
                                 uint32_t flags, uint64_t timestamp_us,
                                 uint32_t input_tag)
{
    nabu_hfi_session_etb_compressed_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    memset(&pkt, 0, sizeof(pkt));
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_EMPTY_BUFFER;
    pkt.shdr.session_id   = session_id;
    pkt.time_stamp_hi     = (uint32_t)(timestamp_us >> 32);
    pkt.time_stamp_lo     = (uint32_t)(timestamp_us & 0xffffffffu);
    pkt.flags             = flags;
    pkt.offset            = offset;
    pkt.alloc_len         = alloc_len;
    pkt.filled_len        = filled_len;
    pkt.input_tag         = input_tag;
    pkt.packet_buffer     = device_addr;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_build_session_ftb(void *buf, size_t cap, uint32_t session_id,
                                 uint32_t stream_id, uint32_t device_addr,
                                 uint32_t alloc_len, uint32_t output_tag)
{
    nabu_hfi_session_ftb_pkt_t pkt;

    if (!buf || cap < sizeof(pkt)) {
        return NABU_HFI_ERR_SMALL;
    }
    if (!device_addr) {
        return NABU_HFI_ERR_INVAL;
    }
    memset(&pkt, 0, sizeof(pkt));
    pkt.shdr.hdr.size     = (uint32_t)sizeof(pkt);
    pkt.shdr.hdr.pkt_type = NABU_HFI_CMD_SESSION_FILL_BUFFER;
    pkt.shdr.session_id   = session_id;
    pkt.stream_id         = stream_id;
    pkt.alloc_len         = alloc_len;
    pkt.output_tag        = output_tag;
    pkt.packet_buffer     = device_addr;
    memcpy(buf, &pkt, sizeof(pkt));
    return (int)sizeof(pkt);
}

int nabu_venus_parse_session_done(const void *pkt, size_t pkt_len, nabu_hfi_session_resp_t *out)
{
    nabu_hfi_msg_session_done_pkt_t msg;
    const uint8_t *b = (const uint8_t *)pkt;

    if (!pkt || !out || pkt_len < sizeof(msg)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&msg, b, sizeof(msg));
    if (msg.shdr.hdr.size < sizeof(msg) || msg.shdr.hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    memset(out, 0, sizeof(*out));
    out->session_id = msg.shdr.session_id;
    out->error_type = msg.error_type;
    if (msg.shdr.hdr.pkt_type == NABU_HFI_MSG_SESSION_FLUSH) {
        if (msg.shdr.hdr.size < sizeof(nabu_hfi_msg_session_flush_done_pkt_t)) {
            return NABU_HFI_ERR_BADMSG;
        }
        memcpy(&out->flush_type, b + sizeof(msg), sizeof(uint32_t));
    }
    return NABU_HFI_OK;
}

int nabu_venus_parse_session_ebd(const void *pkt, size_t pkt_len, nabu_hfi_ebd_info_t *out)
{
    nabu_hfi_msg_session_ebd_pkt_t msg;

    if (!pkt || !out || pkt_len < sizeof(msg)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&msg, pkt, sizeof(msg));
    if (msg.shdr.hdr.pkt_type != NABU_HFI_MSG_SESSION_EMPTY_BUFFER ||
        msg.shdr.hdr.size < sizeof(msg) || msg.shdr.hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    out->session_id    = msg.shdr.session_id;
    out->error_type    = msg.error_type;
    out->offset        = msg.offset;
    out->filled_len    = msg.filled_len;
    out->input_tag     = msg.input_tag;
    out->packet_buffer = msg.packet_buffer;
    return NABU_HFI_OK;
}

int nabu_venus_parse_session_fbd(const void *pkt, size_t pkt_len, nabu_hfi_fbd_info_t *out)
{
    nabu_hfi_msg_session_fbd_uncomp_pkt_t msg;

    if (!pkt || !out || pkt_len < sizeof(msg)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&msg, pkt, sizeof(msg));
    if (msg.shdr.hdr.pkt_type != NABU_HFI_MSG_SESSION_FILL_BUFFER ||
        msg.shdr.hdr.size < sizeof(msg) || msg.shdr.hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }
    out->session_id    = msg.shdr.session_id;
    out->stream_id     = msg.stream_id;
    out->error_type    = msg.error_type;
    out->timestamp_us  = ((uint64_t)msg.time_stamp_hi << 32) | msg.time_stamp_lo;
    out->flags         = msg.flags;
    out->alloc_len     = msg.alloc_len;
    out->filled_len    = msg.filled_len;
    out->offset        = msg.offset;
    out->frame_width   = msg.frame_width;
    out->frame_height  = msg.frame_height;
    out->output_tag    = msg.output_tag;
    out->picture_type  = msg.picture_type;
    out->packet_buffer = msg.packet_buffer;
    return NABU_HFI_OK;
}

int nabu_venus_parse_session_bufreqs(const void *pkt, size_t pkt_len, nabu_hfi_bufreqs_info_t *out)
{
    nabu_hfi_msg_session_prop_info_hdr_t hdr;
    const uint8_t *b = (const uint8_t *)pkt;
    size_t rem, idx = 0u;

    if (!pkt || !out || pkt_len < sizeof(hdr)) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.shdr.hdr.pkt_type != NABU_HFI_MSG_SESSION_PROPERTY_INFO ||
        hdr.shdr.hdr.size < sizeof(hdr) || hdr.shdr.hdr.size > pkt_len ||
        hdr.num_properties == 0u || hdr.property != NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS) {
        return NABU_HFI_ERR_BADMSG;
    }

    rem = (size_t)hdr.shdr.hdr.size - sizeof(hdr);
    if (rem == 0u || (rem % sizeof(nabu_hfi_buffer_requirements_t)) != 0u) {
        return NABU_HFI_ERR_BADMSG;
    }

    memset(out, 0, sizeof(*out));
    out->session_id = hdr.shdr.session_id;

    b += sizeof(hdr);
    while (rem >= sizeof(nabu_hfi_buffer_requirements_t) && idx < NABU_HFI_BUFFER_TYPE_MAX) {
        memcpy(&out->req[idx], b, sizeof(nabu_hfi_buffer_requirements_t));
        b += sizeof(nabu_hfi_buffer_requirements_t);
        rem -= sizeof(nabu_hfi_buffer_requirements_t);
        idx++;
    }
    out->count = (uint32_t)idx;
    return NABU_HFI_OK;
}

int nabu_venus_parse_session_event(const void *pkt, size_t pkt_len, nabu_hfi_session_event_t *out)
{
    nabu_hfi_pkt_hdr_t hdr;
    const uint8_t *b = (const uint8_t *)pkt;
    const size_t base_sz = sizeof(nabu_hfi_msg_event_notify_pkt_t);

    if (!pkt || !out || pkt_len < base_sz) {
        return NABU_HFI_ERR_INVAL;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.pkt_type != NABU_HFI_MSG_EVENT_NOTIFY ||
        hdr.size < base_sz || hdr.size > pkt_len) {
        return NABU_HFI_ERR_BADMSG;
    }

    memset(out, 0, sizeof(*out));
    memcpy(&out->session_id,  b + 8u,  4u);
    memcpy(&out->event_id,    b + 12u, 4u);
    memcpy(&out->event_data1, b + 16u, 4u);
    memcpy(&out->event_data2, b + 20u, 4u);

    if (out->event_id == NABU_HFI_EVENT_RELEASE_BUFFER_REFERENCE) {
        if (hdr.size >= base_sz + 12u) {
            memcpy(&out->rel_packet_buffer, b + base_sz, 4u);
            memcpy(&out->rel_output_tag,    b + base_sz + 8u, 4u);
        }
        return NABU_HFI_OK;
    }

    if (out->event_id == NABU_HFI_EVENT_SESSION_SEQUENCE_CHANGED) {
        uint32_t num_props = out->event_data2;
        const uint8_t *p = b + base_sz;
        size_t rem = (size_t)hdr.size - base_sz;

        while (num_props > 0u && rem >= 4u) {
            uint32_t ptype = 0u;
            size_t step = 0u;
            memcpy(&ptype, p, 4u);
            p += 4u;
            rem -= 4u;

            switch (ptype) {
            case NABU_HFI_PROPERTY_PARAM_FRAME_SIZE: {
                uint32_t fs[3];
                if (rem < sizeof(fs)) return NABU_HFI_ERR_BADMSG;
                memcpy(fs, p, sizeof(fs));
                out->width  = fs[1];
                out->height = fs[2];
                step = sizeof(fs);
                break;
            }
            case NABU_HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT: {
                uint32_t pl[2];
                if (rem < sizeof(pl)) return NABU_HFI_ERR_BADMSG;
                memcpy(pl, p, sizeof(pl));
                out->profile = pl[0];
                out->level   = pl[1];
                step = sizeof(pl);
                break;
            }
            case NABU_HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH: {
                uint32_t bd[2];
                if (rem < sizeof(bd)) return NABU_HFI_ERR_BADMSG;
                memcpy(bd, p, sizeof(bd));
                out->bit_depth = bd[1];
                step = sizeof(bd);
                break;
            }
            case NABU_HFI_PROPERTY_PARAM_VDEC_PIC_STRUCT: {
                uint32_t ps = 0u;
                if (rem < 4u) return NABU_HFI_ERR_BADMSG;
                memcpy(&ps, p, 4u);
                out->pic_struct = ps;
                step = 4u;
                break;
            }
            case NABU_HFI_PROPERTY_PARAM_VDEC_COLOUR_SPACE:
            case NABU_HFI_PROPERTY_CONFIG_VDEC_ENTROPY: {
                if (rem < 4u) return NABU_HFI_ERR_BADMSG;
                step = 4u;
                break;
            }
            case NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS: {
                nabu_hfi_buffer_requirements_t br;
                if (rem < sizeof(br)) return NABU_HFI_ERR_BADMSG;
                memcpy(&br, p, sizeof(br));
                out->buf_count = nabu_hfi_bufreq_count_min_4xx(&br);
                step = sizeof(br);
                break;
            }
            case NABU_HFI_INDEX_EXTRADATA_INPUT_CROP: {
                uint32_t crop[7];
                if (rem < sizeof(crop)) return NABU_HFI_ERR_BADMSG;
                memcpy(crop, p, sizeof(crop));
                out->crop_left   = crop[3];
                out->crop_top    = crop[4];
                out->crop_width  = crop[5];
                out->crop_height = crop[6];
                step = sizeof(crop);
                break;
            }
            case NABU_HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS: {
                uint32_t dpb[5];
                if (rem < sizeof(dpb)) return NABU_HFI_ERR_BADMSG;
                memcpy(dpb, p, sizeof(dpb));
                out->buf_count = dpb[4]; /* fw_min_cnt */
                step = sizeof(dpb);
                break;
            }
            default:
                /* Unknown property in sequence change: stop scanning safely */
                return NABU_HFI_OK;
            }

            p += step;
            rem -= step;
            num_props--;
        }
    }

    return NABU_HFI_OK;
}

uint32_t nabu_venus_framesz_nv12(uint32_t width, uint32_t height)
{
    const uint32_t y_stride  = align_up_u32(width, 128u);
    const uint32_t uv_stride = align_up_u32(width, 128u);
    const uint32_t y_sclines = align_up_u32(height, 32u);
    const uint32_t uv_sclines = align_up_u32((height + 1u) >> 1, 16u);
    const uint32_t y_plane   = y_stride * y_sclines;
    const uint32_t uv_plane  = uv_stride * uv_sclines + 4096u;
    const uint32_t size      = y_plane + uv_plane + 8192u;
    return align_up_u32(size, 4096u);
}

uint32_t nabu_venus_framesz_nv12_ubwc(uint32_t width, uint32_t height)
{
    const uint32_t y_meta_stride = align_up_u32(div_round_up_u32(width, 32u), 64u);
    const uint32_t y_meta_plane  = align_up_u32(y_meta_stride * align_up_u32(div_round_up_u32(height, 8u), 16u), 4096u);

    const uint32_t y_stride      = align_up_u32(width, 128u);
    const uint32_t y_plane       = align_up_u32(y_stride * align_up_u32(height, 32u), 4096u);

    const uint32_t uv_meta_stride = align_up_u32(div_round_up_u32(width / 2u, 16u), 64u);
    const uint32_t uv_meta_plane  = align_up_u32(uv_meta_stride * align_up_u32(div_round_up_u32(height / 2u, 8u), 16u), 4096u);

    const uint32_t uv_stride     = align_up_u32(width, 128u);
    const uint32_t uv_plane      = align_up_u32(uv_stride * align_up_u32(height / 2u, 32u), 4096u);

    const uint32_t extra = (16384u > y_stride * 48u) ? 16384u : (y_stride * 48u);
    return align_up_u32(y_meta_plane + y_plane + uv_meta_plane + uv_plane + extra, 4096u);
}

uint32_t nabu_venus_framesz_compressed(uint32_t width, uint32_t height)
{
    uint32_t sz = align_up_u32(height, 32u) * align_up_u32(width, 32u) * 3u / 4u;
    if (width < 1280u || height < 720u) {
        sz *= 8u;
    }
    if (sz < 2u * 1024u * 1024u) {
        sz = 2u * 1024u * 1024u;
    }
    return align_up_u32(sz, 4096u);
}
