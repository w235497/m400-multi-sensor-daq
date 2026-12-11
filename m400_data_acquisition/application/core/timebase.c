/**
 * @file    timebase.c
 * @brief   「飞机时基 → 妙算3 单调钟」偏移估计实现（精简版）。
 */

#include "timebase.h"
#include "config.h"

#include <string.h>

void daq_timebase_init(DaqTimebase *tb)
{
    if (!tb) return;
    memset(tb, 0, sizeof(*tb));
}

uint64_t daq_timebase_compose(uint32_t millisecond, uint32_t microsecond)
{
    /* 真机实测 microsecond == millisecond*1000（完整微秒数），
     * 若还叠加 us 会把时间戳放大 2 倍，故只有余数型才退回 ms*1000+us。 */
    if (microsecond < 1000u && millisecond > 0u) {
        return (uint64_t) millisecond * 1000ull + (uint64_t) microsecond;
    }
    return (uint64_t) millisecond * 1000ull;
}

void daq_timebase_note_air_to_local(DaqTimebase *tb, uint64_t air_us,
                                    uint64_t local_us)
{
    const DaqConfig *cfg = daq_config_get();
    int64_t off;
    if (!tb) return;
    if (tb->air_local_valid) return;                     /* 已定，不再改 */
    if (tb->air_local_n >= DAQ_TB_OFFSET_SAMPLES) return; /* 样本已够 */

    off = (int64_t) air_us - (int64_t) local_us;
    if (tb->air_local_n == 0) {
        tb->air_local_off_min = off;
        tb->air_local_off_max = off;
        tb->air_local_offset_us = off;
    } else {
        if (off < tb->air_local_off_min) tb->air_local_off_min = off;
        if (off > tb->air_local_off_max) tb->air_local_off_max = off;
        /* 取最大值：测得值 = 真实偏移 - 传输延迟，max 对应最小延迟那次 */
        tb->air_local_offset_us = tb->air_local_off_max;
    }
    tb->air_local_n++;

    if (tb->air_local_n >= DAQ_TB_OFFSET_SAMPLES) {
        tb->air_local_jitter_us =
            (unsigned long) (tb->air_local_off_max - tb->air_local_off_min);
        if (tb->air_local_jitter_us <= (unsigned long) cfg->timebase_jitter_limit_us) {
            tb->air_local_valid = 1;
        }
        /* 抖动超标：保持 invalid，换算链路不可用（调用方保留原时域） */
    }
}

int daq_timebase_air_to_local(const DaqTimebase *tb, uint64_t air_us,
                              uint64_t *out_local_us)
{
    if (!tb || !out_local_us) return -1;
    if (!tb->air_local_valid) return -1;
    *out_local_us = (uint64_t) ((int64_t) air_us - tb->air_local_offset_us);
    return 0;
}

int64_t daq_timebase_offset_us(const DaqTimebase *tb)
{
    return tb ? tb->air_local_offset_us : 0;
}

int daq_timebase_air_sync_ok(const DaqTimebase *tb)
{
    return (tb && tb->air_local_valid) ? 1 : 0;
}

int daq_timebase_air_offset_pending(const DaqTimebase *tb)
{
    if (!tb) return 0;                       /* 无时基 -> 永远不会换算，不用缓冲 */
    if (tb->air_local_valid) return 0;       /* 已确定 -> 直接换算写 */
    return (tb->air_local_n < DAQ_TB_OFFSET_SAMPLES) ? 1 : 0;
}

/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/