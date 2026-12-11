/**
 * @file    timebase.h
 * @brief   时基模块（精简版）—— 只负责「飞机时基 → 妙算3 单调钟」的偏移估计。
 *
 * 为什么需要它：
 *   位姿（DjiFcSubscription）的时间戳来自飞控时基，FVPVideo 的时间戳直接打
 *   妙算3 的 CLOCK_MONOTONIC 单调钟，两者不是同一个钟，不能直接做差对齐。
 *   本模块用前 N 个位置回调的「飞机时间戳 vs 到达时刻」实测偏移，把位姿
 *   时间戳换算到和 FPV 同一个钟上。
 *
 * 关键洞察：对齐只要求"同一个钟"，不要求这个钟绝对准。
 *
 * 归属：公共层（core/），供 capture/ 下各采集模块复用。
 */

#ifndef CORE_TIMEBASE_H
#define CORE_TIMEBASE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 偏移估计用的样本数（前 N 个位置回调）。50Hz 下约 1.3 秒。
 *  注意：该值还与位姿的静态缓冲容量耦合（pose_capture.c 的 POSE_MAX_PENDING），
 *  故保持编译期常量；运行时调参请改 core/config.h 的 timebase_jitter_limit_us。 */
#define DAQ_TB_OFFSET_SAMPLES 64ul

typedef struct {
    int           air_local_valid;      /* 偏移是否已确定 */
    int64_t       air_local_offset_us;  /* 飞机时间戳 - 妙算3单调钟（微秒） */
    unsigned long air_local_n;          /* 参与估计的样本数 */
    unsigned long air_local_jitter_us;  /* 前 N 个样本的极差自检值 */
    int64_t       air_local_off_min;
    int64_t       air_local_off_max;
} DaqTimebase;

void daq_timebase_init(DaqTimebase *tb);

/**
 * 把官方 T_DjiDataTimestamp 的两个字段合成微秒。
 * 真机实测 microsecond == millisecond*1000（完整微秒数，非毫秒内余数），
 * 此时正确口径是只用 ms（ms*1000）；仅当 microsecond<1000 且为余数型时
 * 才退回 ms*1000+us。手写 ms*1000+us 会把时间戳放大 2 倍。
 */
uint64_t daq_timebase_compose(uint32_t millisecond, uint32_t microsecond);

/**
 * 记录一次「飞机时间戳 vs 到达时刻」样本用于估计固定偏移。
 * @param air_us   飞机时基时间戳（用 daq_timebase_compose 合成）
 * @param local_us 该数据到达时的妙算3 CLOCK_MONOTONIC 时间戳
 * 前 DAQ_TB_OFFSET_SAMPLES 个样本参与估计；取测得偏移最大值（最小延迟那笔），
 * 极差超过配置的抖动门槛（timebase_jitter_limit_us）时不启用换算。 */
void daq_timebase_note_air_to_local(DaqTimebase *tb, uint64_t air_us, uint64_t local_us);

/**
 * 把飞机时基时间戳换算到妙算3单调钟。
 * @return 0 成功；-1 偏移未确定或不可信（调用方必须保留原值时域）。
 */
int daq_timebase_air_to_local(const DaqTimebase *tb, uint64_t air_us,
                              uint64_t *out_local_us);

/** 偏移量（微秒）。未确定时返回 0。 */
int64_t daq_timebase_offset_us(const DaqTimebase *tb);

/** 换算链路是否可用（偏移已确定且抖动达标）。 */
int daq_timebase_air_sync_ok(const DaqTimebase *tb);

/**
 * 偏移是否处于「待定」状态（样本还没攒够）。
 * 位姿适配器靠它决定「缓冲还是直接写」：
 *   待定 -> 缓冲（偏移马上定下来，避免同一 pose.bin 混两种时基）
 *   已拒绝/无时基 -> 直接写原时域（永远不会换算，缓冲只会白占地方）
 */
int daq_timebase_air_offset_pending(const DaqTimebase *tb);

#ifdef __cplusplus
}
#endif

#endif /* CORE_TIMEBASE_H */
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/