#include "h264_sps.h"
#include <string.h>

typedef struct { const uint8_t *p; size_t bits, at; int bad; } Bits;
static uint32_t read_bits(Bits *b, unsigned n)
{
    uint32_t value = 0;
    if (n > 32 || b->at > b->bits || n > b->bits - b->at) { b->bad = 1; return 0; }
    for (unsigned i = 0; i < n; ++i, ++b->at)
        value = (value << 1) | ((b->p[b->at / 8] >> (7 - b->at % 8)) & 1u);
    return value;
}
/* 无符号Exp-Golomb：最多30个前导零，限制异常输入造成的移位及循环。 */
static uint32_t ue(Bits *b)
{
    unsigned zeros = 0;
    while (!b->bad && read_bits(b, 1) == 0) {
        if (++zeros > 30) { b->bad = 1; return 0; }
    }
    if (b->bad) return 0;
    return ((1u << zeros) - 1u) + read_bits(b, zeros);
}
static int64_t se(Bits *b)
{
    uint32_t v = ue(b);
    return (v & 1u) ? ((int64_t)v + 1) / 2 : -(int64_t)v / 2;
}
static int high_profile(unsigned p)
{
    switch (p) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86:
    case 118: case 128: case 138: case 139: case 134: case 135: return 1;
    default: return 0;
    }
}
int daq_h264_parse_sps(const uint8_t *nal, size_t len, DaqVideoParameters *out)
{
    uint8_t rbsp[DAQ_SPS_MAX_BYTES];
    size_t count = 0;
    unsigned zeros = 0;
    if (!nal || !out || len < 5 || len > DAQ_SPS_MAX_BYTES ||
        (nal[0] & 0x80u) || (nal[0] & 31u) != 7u) return -1;
    /* EBSP去除00 00 03防竞争字节；03后必须存在且在00..03之间。
     * 不直接把整个NAL按结构体读取，H264字段多数按位编码。 */
    for (size_t i = 1; i < len; ++i) {
        unsigned v = nal[i];
        if (zeros >= 2 && v == 3) {
            if (i + 1 >= len || nal[i + 1] > 3) return -1;
            zeros = 0; continue;
        }
        rbsp[count++] = (uint8_t)v;
        zeros = v == 0 ? zeros + 1 : 0;
    }
    Bits b = {rbsp, count * 8, 0, 0};
    DaqVideoParameters r = {0};
    r.profile_idc = read_bits(&b, 8);
    unsigned constraints = read_bits(&b, 8);
    r.level_idc = read_bits(&b, 8);
    r.sps_id = ue(&b);
    if ((constraints & 3u) || r.sps_id > 31) return -1;
    unsigned chroma = 1, separate = 0;
    if (high_profile(r.profile_idc)) {
        chroma = ue(&b);
        if (chroma > 3) return -1;
        if (chroma == 3) separate = read_bits(&b, 1);
        if (ue(&b) > 6 || ue(&b) > 6) return -1; /* bit_depth_minus8 */
        (void)read_bits(&b, 1);
        if (read_bits(&b, 1)) {
            for (unsigned i = 0; i < (chroma == 3 ? 12u : 8u) && !b.bad; ++i) {
                if (read_bits(&b, 1)) {
                    int last = 8, next = 8;
                    for (unsigned j = 0; j < (i < 6 ? 16u : 64u) && !b.bad; ++j) {
                        if (next) {
                            int64_t delta = se(&b);
                            if (delta < -128 || delta > 127) return -1;
                            next = (last + (int)delta + 256) % 256;
                        }
                        last = next ? next : last;
                    }
                }
            }
        }
    } else if (r.profile_idc != 66 && r.profile_idc != 77 && r.profile_idc != 88) return -1;
    if (ue(&b) > 12) return -1; /* log2_max_frame_num_minus4 */
    unsigned poc = ue(&b);
    if (poc == 0) { if (ue(&b) > 12) return -1; }
    else if (poc == 1) {
        (void)read_bits(&b, 1); (void)se(&b); (void)se(&b);
        unsigned n = ue(&b);
        if (n > 255) return -1;
        for (unsigned i = 0; i < n && !b.bad; ++i) (void)se(&b);
    } else if (poc > 2) return -1;
    if (ue(&b) > 16) return -1; /* max_num_ref_frames */
    (void)read_bits(&b, 1);
    uint64_t wmb = (uint64_t)ue(&b) + 1, hmu = (uint64_t)ue(&b) + 1;
    unsigned frame_only = read_bits(&b, 1);
    if (!frame_only) (void)read_bits(&b, 1);
    (void)read_bits(&b, 1);
    uint64_t left = 0, right = 0, top = 0, bottom = 0;
    if (read_bits(&b, 1)) { left = ue(&b); right = ue(&b); top = ue(&b); bottom = ue(&b); }
    (void)read_bits(&b, 1); /* vui_parameters_present_flag；本版不提取帧率。 */
    unsigned array = separate ? 0 : chroma;
    unsigned crop_x = (array == 1 || array == 2) ? 2 : 1;
    unsigned crop_y = (2 - frame_only) * (array == 1 ? 2 : 1);
    uint64_t width = wmb * 16, height = hmu * 16 * (2 - frame_only);
    uint64_t crop_w = (left + right) * crop_x, crop_h = (top + bottom) * crop_y;
    /* 16384是本工具的防异常数值上限，不是对所有H264规格的完整认证。 */
    if (b.bad || crop_w >= width || crop_h >= height || width > 16384 || height > 16384) return -1;
    r.width = (unsigned)(width - crop_w); r.height = (unsigned)(height - crop_h);
    r.valid = 1;
    *out = r;
    return 0;
}
