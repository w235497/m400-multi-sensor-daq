#ifndef CORE_H264_SPS_H
#define CORE_H264_SPS_H
#include <stddef.h>
#include <stdint.h>
#define DAQ_SPS_MAX_BYTES 4096u
/* 描述一份已解析SPS，尚不表示PPS/切片已经引用它，也不是相机曝光参数。
 * 本版不猜测帧率。version/source字段由视频写线程填入，valid=0表示未知。 */
typedef struct {
    unsigned valid, version, sps_id, width, height, profile_idc, level_idc;
    uint64_t source_us, chunk_seq, stream_offset;
} DaqVideoParameters;
/* 输入包含1字节NAL头，不包含Annex-B起始码。成功才修改out。
 * 返回0成功、-1损坏/不支持/越界；所有读取和循环有上限，不解码图像。 */
int daq_h264_parse_sps(const uint8_t *nal, size_t len, DaqVideoParameters *out);
#endif
