/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Venus 4.x HFI 4XX Session Packet Codec & Buffer Size Helpers.
 *
 * Pure C11, zero kernel dependencies — compiles both into XNU (libNabuPeripherals.a)
 * and into host unit tests (tools/test_nabu_venus_session.c).
 *
 * Every packet ID, struct layout, and property ID is cross-checked against Linux 6.18.39:
 *   drivers/media/platform/qcom/venus/{hfi_cmds.h,hfi_cmds.c,hfi_msgs.h,hfi_msgs.c,hfi_helper.h,helpers.c}
 */
#ifndef NABU_VENUS_SESSION_H
#define NABU_VENUS_SESSION_H

#include "NabuVenusHfi.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Session Domain & Codec Constants ---- */
#define NABU_HFI_SESSION_TYPE_ENC                       0x1u
#define NABU_HFI_SESSION_TYPE_DEC                       0x2u

#define NABU_HFI_VIDEO_CODEC_H264                       0x00000002u
#define NABU_HFI_VIDEO_CODEC_VP8                        0x00001000u
#define NABU_HFI_VIDEO_CODEC_HEVC                       0x00002000u
#define NABU_HFI_VIDEO_CODEC_VP9                        0x00004000u

/* ---- Session Command IDs (hfi_cmds.h) ---- */
#define NABU_HFI_CMD_SYS_SESSION_INIT                   0x10007u
#define NABU_HFI_CMD_SYS_SESSION_END                    0x10008u
#define NABU_HFI_CMD_SYS_SESSION_ABORT                  0x210001u

#define NABU_HFI_CMD_SESSION_SET_PROPERTY               0x11001u
#define NABU_HFI_CMD_SESSION_SET_BUFFERS                0x11002u
#define NABU_HFI_CMD_SESSION_LOAD_RESOURCES             0x211001u
#define NABU_HFI_CMD_SESSION_START                      0x211002u
#define NABU_HFI_CMD_SESSION_STOP                       0x211003u
#define NABU_HFI_CMD_SESSION_EMPTY_BUFFER               0x211004u
#define NABU_HFI_CMD_SESSION_FILL_BUFFER                0x211005u
#define NABU_HFI_CMD_SESSION_FLUSH                      0x211008u
#define NABU_HFI_CMD_SESSION_GET_PROPERTY               0x211009u
#define NABU_HFI_CMD_SESSION_RELEASE_BUFFERS            0x21100bu
#define NABU_HFI_CMD_SESSION_RELEASE_RESOURCES          0x21100cu
#define NABU_HFI_CMD_SESSION_CONTINUE                   0x21100du

/* ---- Session Message IDs (hfi_msgs.h) ---- */
#define NABU_HFI_MSG_SYS_SESSION_INIT                   0x20006u
#define NABU_HFI_MSG_SYS_SESSION_END                    0x20007u
#define NABU_HFI_MSG_SYS_SESSION_ABORT                  0x220004u

#define NABU_HFI_MSG_SESSION_LOAD_RESOURCES             0x221001u
#define NABU_HFI_MSG_SESSION_START                      0x221002u
#define NABU_HFI_MSG_SESSION_STOP                       0x221003u
#define NABU_HFI_MSG_SESSION_FLUSH                      0x221006u
#define NABU_HFI_MSG_SESSION_EMPTY_BUFFER               0x221007u
#define NABU_HFI_MSG_SESSION_FILL_BUFFER                0x221008u
#define NABU_HFI_MSG_SESSION_PROPERTY_INFO              0x221009u
#define NABU_HFI_MSG_SESSION_RELEASE_RESOURCES          0x22100au
#define NABU_HFI_MSG_SESSION_RELEASE_BUFFERS            0x22100cu

/* ---- Buffer Types (HFI_VERSION_4XX, hfi_helper.h) ---- */
#define NABU_HFI_BUFFER_INPUT                           0x1u
#define NABU_HFI_BUFFER_OUTPUT                          0x2u
#define NABU_HFI_BUFFER_OUTPUT2                         0x3u
#define NABU_HFI_BUFFER_INTERNAL_PERSIST                0x4u
#define NABU_HFI_BUFFER_INTERNAL_PERSIST_1              0x5u
#define NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX            0x6u
#define NABU_HFI_BUFFER_INTERNAL_SCRATCH_1_4XX          0x7u
#define NABU_HFI_BUFFER_INTERNAL_SCRATCH_2_4XX          0x8u
#define NABU_HFI_BUFFER_TYPE_MAX                        11u

/* ---- Property IDs (hfi_helper.h) ---- */
#define NABU_HFI_PROPERTY_PARAM_FRAME_SIZE              0x1001u
#define NABU_HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT 0x1003u
#define NABU_HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT   0x1005u
#define NABU_HFI_PROPERTY_PARAM_WORK_MODE               0x1015u
#define NABU_HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE       0x2002u

#define NABU_HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL     0x201001u
#define NABU_HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL      0x20100cu
#define NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS    0x202001u

#define NABU_HFI_PROPERTY_PARAM_VDEC_MULTI_STREAM       0x1003001u
#define NABU_HFI_PROPERTY_PARAM_VDEC_CONCEAL_COLOR      0x1003002u
#define NABU_HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH     0x1003007u
#define NABU_HFI_PROPERTY_PARAM_VDEC_PIC_STRUCT         0x1003009u
#define NABU_HFI_PROPERTY_PARAM_VDEC_COLOUR_SPACE       0x100300au
#define NABU_HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER       0x1203005u
#define NABU_HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS         0x120300eu
#define NABU_HFI_PROPERTY_CONFIG_VDEC_ENTROPY           0x1204004u
#define NABU_HFI_INDEX_EXTRADATA_INPUT_CROP             0x0700000eu

/* ---- Property Values (hfi_helper.h) ---- */
#define NABU_HFI_COLOR_FORMAT_NV12                      0x0002u
#define NABU_HFI_COLOR_FORMAT_NV12_UBWC                 0x8002u
#define NABU_HFI_COLOR_FORMAT_P010                      0x4003u
#define NABU_HFI_COLOR_FORMAT_YUV420_TP10_UBWC          0xc002u

#define NABU_HFI_VIDC_WORK_MODE_1                       1u
#define NABU_HFI_VIDC_WORK_MODE_2                       2u
#define NABU_HFI_VIDC_CORE_ID_DEFAULT                   0u
#define NABU_HFI_VIDC_CORE_ID_1                         1u

#define NABU_HFI_OUTPUT_ORDER_DISPLAY                   0x1000001u
#define NABU_HFI_OUTPUT_ORDER_DECODE                    0x1000002u

#define NABU_HFI_FLUSH_INPUT                            0x1000001u
#define NABU_HFI_FLUSH_OUTPUT                           0x1000002u
#define NABU_HFI_FLUSH_OUTPUT2                          0x1000003u
#define NABU_HFI_FLUSH_ALL                              0x1000004u

/* ---- Event IDs & Sub-types (hfi_helper.h) ---- */
#define NABU_HFI_EVENT_DATA_SEQ_CHANGED_SUFFICIENT      0x1000001u
#define NABU_HFI_EVENT_DATA_SEQ_CHANGED_INSUFFICIENT    0x1000002u
#define NABU_HFI_EVENT_SESSION_SEQUENCE_CHANGED         0x1000003u
#define NABU_HFI_EVENT_SESSION_PROPERTY_CHANGED         0x1000004u
#define NABU_HFI_EVENT_RELEASE_BUFFER_REFERENCE         0x1000006u

/* ---- Buffer & Picture Flags (hfi_helper.h / hfi_msgs.h) ---- */
#define NABU_HFI_BUFFERFLAG_EOS                         0x00000001u
#define NABU_HFI_BUFFERFLAG_DATACORRUPT                 0x00000008u
#define NABU_HFI_BUFFERFLAG_SYNCFRAME                   0x00000020u
#define NABU_HFI_BUFFERFLAG_CODECCONFIG                 0x00000080u
#define NABU_HFI_BUFFERFLAG_TIMESTAMPINVALID            0x00000100u
#define NABU_HFI_BUFFERFLAG_READONLY                    0x00000200u
#define NABU_HFI_BUFFERFLAG_DROP_FRAME                  0x20000000u

#define NABU_HFI_PICTURE_I                              0x00000001u
#define NABU_HFI_PICTURE_P                              0x00000002u
#define NABU_HFI_PICTURE_B                              0x00000004u
#define NABU_HFI_PICTURE_IDR                            0x00000008u

#define NABU_HFI_VIDC_BITDEPTH_8                        0x00000u
#define NABU_HFI_VIDC_BITDEPTH_10                       0x20002u

/* ---- Wire Structures (exact match to Linux hfi_cmds.h / hfi_msgs.h / hfi_helper.h) ---- */
typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t session_domain;
    uint32_t session_codec;
} nabu_hfi_session_init_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
} nabu_hfi_session_simple_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t flush_type;
} nabu_hfi_session_flush_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t num_properties;
    uint32_t data;
} nabu_hfi_session_get_property_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t num_properties;
    uint32_t property;
} nabu_hfi_session_set_property_hdr_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t buffer_type;
    uint32_t buffer_size;
    uint32_t extradata_size;
    uint32_t min_buffer_size;
    uint32_t num_buffers;
} nabu_hfi_session_set_buffers_hdr_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t buffer_type;
    uint32_t buffer_size;
    uint32_t extradata_size;
    uint32_t response_req;
    uint32_t num_buffers;
} nabu_hfi_session_release_buffers_hdr_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t time_stamp_hi;
    uint32_t time_stamp_lo;
    uint32_t flags;
    uint32_t mark_target;
    uint32_t mark_data;
    uint32_t offset;
    uint32_t alloc_len;
    uint32_t filled_len;
    uint32_t input_tag;
    uint32_t packet_buffer;
    uint32_t extradata_buffer;
    uint32_t data;
} nabu_hfi_session_etb_compressed_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t stream_id;
    uint32_t offset;
    uint32_t alloc_len;
    uint32_t filled_len;
    uint32_t output_tag;
    uint32_t packet_buffer;
    uint32_t extradata_buffer;
    uint32_t data;
} nabu_hfi_session_ftb_pkt_t;

typedef struct {
    uint32_t type;
    uint32_t size;
    uint32_t region_size;
    uint32_t hold_count;   /* HFI 4XX: count_min! */
    uint32_t count_min;    /* HFI 4XX: count_min_host! */
    uint32_t count_actual;
    uint32_t contiguous;
    uint32_t alignment;
} nabu_hfi_buffer_requirements_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t error_type;
} nabu_hfi_msg_session_done_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t error_type;
    uint32_t flush_type;
} nabu_hfi_msg_session_flush_done_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t error_type;
    uint32_t offset;
    uint32_t filled_len;
    uint32_t input_tag;
    uint32_t packet_buffer;
    uint32_t extradata_buffer;
} nabu_hfi_msg_session_ebd_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t stream_id;
    uint32_t view_id;
    uint32_t error_type;
    uint32_t time_stamp_hi;
    uint32_t time_stamp_lo;
    uint32_t flags;
    uint32_t mark_target;
    uint32_t mark_data;
    uint32_t stats;
    uint32_t alloc_len;
    uint32_t filled_len;
    uint32_t offset;
    uint32_t frame_width;
    uint32_t frame_height;
    uint32_t start_x_coord;
    uint32_t start_y_coord;
    uint32_t input_tag;
    uint32_t input_tag2;
    uint32_t output_tag;
    uint32_t picture_type;
    uint32_t packet_buffer;
    uint32_t extradata_buffer;
} nabu_hfi_msg_session_fbd_uncomp_pkt_t;

typedef struct {
    nabu_hfi_session_hdr_pkt_t shdr;
    uint32_t num_properties;
    uint32_t property;
} nabu_hfi_msg_session_prop_info_hdr_t;

/* ---- High-Level Parsed Outputs ---- */
typedef struct {
    uint32_t session_id;
    uint32_t error_type;
    uint32_t flush_type; /* valid for HFI_MSG_SESSION_FLUSH */
} nabu_hfi_session_resp_t;

typedef struct {
    uint32_t session_id;
    uint32_t error_type;
    uint32_t offset;
    uint32_t filled_len;
    uint32_t input_tag;
    uint32_t packet_buffer;
} nabu_hfi_ebd_info_t;

typedef struct {
    uint32_t session_id;
    uint32_t stream_id;
    uint32_t error_type;
    uint64_t timestamp_us;
    uint32_t flags;
    uint32_t alloc_len;
    uint32_t filled_len;
    uint32_t offset;
    uint32_t frame_width;
    uint32_t frame_height;
    uint32_t output_tag;
    uint32_t picture_type;
    uint32_t packet_buffer;
} nabu_hfi_fbd_info_t;

typedef struct {
    uint32_t session_id;
    uint32_t count;
    nabu_hfi_buffer_requirements_t req[NABU_HFI_BUFFER_TYPE_MAX];
} nabu_hfi_bufreqs_info_t;

typedef struct {
    uint32_t session_id;
    uint32_t event_id;
    uint32_t event_data1; /* SUFFICIENT or INSUFFICIENT for SEQ_CHANGED, err for SESSION_ERROR */
    uint32_t event_data2;
    uint32_t width;
    uint32_t height;
    uint32_t crop_left;
    uint32_t crop_top;
    uint32_t crop_width;
    uint32_t crop_height;
    uint32_t profile;
    uint32_t level;
    uint32_t bit_depth;
    uint32_t pic_struct;
    uint32_t buf_count;
    uint32_t rel_packet_buffer;
    uint32_t rel_output_tag;
} nabu_hfi_session_event_t;

/* ---- HFI 4XX Buffer Requirement Accessors ---- */
static inline uint32_t nabu_hfi_bufreq_count_min_4xx(const nabu_hfi_buffer_requirements_t *r) {
    return r ? r->hold_count : 0u;
}
static inline uint32_t nabu_hfi_bufreq_count_min_host_4xx(const nabu_hfi_buffer_requirements_t *r) {
    return r ? r->count_min : 0u;
}

/* ---- Session Command Builders (return packet bytes > 0, or negative NABU_HFI_ERR_*) ---- */
int nabu_venus_build_session_init(void *buf, size_t cap, uint32_t session_id,
                                  uint32_t domain, uint32_t codec);
int nabu_venus_build_session_cmd(void *buf, size_t cap, uint32_t pkt_type, uint32_t session_id);
int nabu_venus_build_session_flush(void *buf, size_t cap, uint32_t session_id, uint32_t flush_type);
int nabu_venus_build_session_get_prop(void *buf, size_t cap, uint32_t session_id, uint32_t prop_id);

/* Property setters (HFI 4XX wire layouts) */
int nabu_venus_build_prop_uncomp_fmt(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t buffer_type, uint32_t color_format);
int nabu_venus_build_prop_frame_size(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t buffer_type, uint32_t width, uint32_t height);
int nabu_venus_build_prop_buf_count_4xx(void *buf, size_t cap, uint32_t session_id,
                                        uint32_t buffer_type, uint32_t count_actual,
                                        uint32_t count_min_host);
int nabu_venus_build_prop_buf_size(void *buf, size_t cap, uint32_t session_id,
                                   uint32_t buffer_type, uint32_t size);
int nabu_venus_build_prop_work_mode(void *buf, size_t cap, uint32_t session_id,
                                    uint32_t work_mode);
int nabu_venus_build_prop_core_usage(void *buf, size_t cap, uint32_t session_id,
                                     uint32_t core_mask);
int nabu_venus_build_prop_multi_stream_4xx(void *buf, size_t cap, uint32_t session_id,
                                           uint32_t buffer_type, uint32_t enable);
int nabu_venus_build_prop_output_order(void *buf, size_t cap, uint32_t session_id,
                                       uint32_t order);
int nabu_venus_build_prop_conceal_color_4xx(void *buf, size_t cap, uint32_t session_id,
                                            uint32_t color_8bit, uint32_t color_10bit);

/* Internal buffer set/release (1 buffer per call, matching Linux helpers.c) */
int nabu_venus_build_session_set_buffer(void *buf, size_t cap, uint32_t session_id,
                                        uint32_t buffer_type, uint32_t buffer_size,
                                        uint32_t device_addr);
int nabu_venus_build_session_release_buffer(void *buf, size_t cap, uint32_t session_id,
                                            uint32_t buffer_type, uint32_t buffer_size,
                                            uint32_t device_addr, uint32_t response_req);

/* Data path: Empty Buffer (compressed input) & Fill Buffer (uncompressed output) */
int nabu_venus_build_session_etb(void *buf, size_t cap, uint32_t session_id,
                                 uint32_t device_addr, uint32_t alloc_len,
                                 uint32_t filled_len, uint32_t offset,
                                 uint32_t flags, uint64_t timestamp_us,
                                 uint32_t input_tag);
int nabu_venus_build_session_ftb(void *buf, size_t cap, uint32_t session_id,
                                 uint32_t stream_id, uint32_t device_addr,
                                 uint32_t alloc_len, uint32_t output_tag);

/* ---- Response & Event Parsers ---- */
int nabu_venus_parse_session_done(const void *pkt, size_t pkt_len, nabu_hfi_session_resp_t *out);
int nabu_venus_parse_session_ebd(const void *pkt, size_t pkt_len, nabu_hfi_ebd_info_t *out);
int nabu_venus_parse_session_fbd(const void *pkt, size_t pkt_len, nabu_hfi_fbd_info_t *out);
int nabu_venus_parse_session_bufreqs(const void *pkt, size_t pkt_len, nabu_hfi_bufreqs_info_t *out);
int nabu_venus_parse_session_event(const void *pkt, size_t pkt_len, nabu_hfi_session_event_t *out);

/* ---- Venus 4.x Frame Size Helpers (exact match to Linux helpers.c) ---- */
uint32_t nabu_venus_framesz_nv12(uint32_t width, uint32_t height);
uint32_t nabu_venus_framesz_nv12_ubwc(uint32_t width, uint32_t height);
uint32_t nabu_venus_framesz_compressed(uint32_t width, uint32_t height);

#ifdef __cplusplus
}
#endif

#endif /* NABU_VENUS_SESSION_H */
