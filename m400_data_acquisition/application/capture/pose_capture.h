/**
 * @file    pose_capture.h
 * @brief   位姿实时采集：订阅 POSITION_FUSED + QUATERNION 合成一条位姿记录，
 *          落盘 pose.bin（64 字节文件头 + 定长 44 字节小端记录）。
 *
 * 文件格式与老项目 M400_project_v07 的 pose.bin 完全一致：
 *   - TIME_SYNCED置位才表示时间已换算到妙算3单调钟；失败记录仍可能是飞控钟；
 *   - flags 位：POS_VALID / ATT_VALID / TIME_SYNCED；
 *   - 经纬度单位：度；姿态单位：度；高度单位：米。
 *
 * 归属：采集层（capture/）。本模块只负责位姿一路的订阅合成与落盘，
 *   时间戳换算依赖 core/timebase.h。
 */

#ifndef POSE_CAPTURE_H
#define POSE_CAPTURE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===================== 磁盘格式常量（与老项目 storage.h 对齐） ===================== */

#define DAQ_POSE_FLAG_POS_VALID   (1u << 0) /* 数值/范围合法且可见卫星>0，粗略说明；跳变不改变此位 */
#define DAQ_POSE_FLAG_ATT_VALID   (1u << 1) /* 姿态字段有效 */
#define DAQ_POSE_FLAG_TIME_SYNCED (1u << 2) /* 时间戳已换算到统一时域（单调钟） */

#define DAQ_POSE_RECORD_SIZE 44u
#define DAQ_FILE_HEADER_SIZE 64u
#define DAQ_FILE_TYPE_POSE   1u

#define DAQ_TIME_DOMAIN_PAYLOAD_LOCAL 2u /* 负载本地单调时基 = 妙算3单调钟 */

#define DAQ_UNIT_LATLON_DEGREE   (1u << 0)
#define DAQ_UNIT_ATTITUDE_DEGREE (1u << 1)
#define DAQ_UNIT_ALT_METER       (1u << 2)

/** 姿态新鲜度窗口（微秒）：位置与姿态间隔超过它，姿态字段按无效处理。
 *  运行时经 core/config.h 的 pose_attitude_fresh_us 配置，默认 100000。 */

/* ===================== 位姿记录 ===================== */

/**
 * 位姿记录语义（磁盘定长 44 字节，显式小端落盘，不直接 memcpy 本结构体）。
 * 字段顺序与传统文档一致：lat 在前、lon 在后（官方结构体是 lon 在前，
 * 必须按名赋值）。
 */
typedef struct {
    uint64_t timestamp_us; /* 时间戳，微秒（时域见文件头） */
    double   lat_deg;      /* 纬度，度 */
    double   lon_deg;      /* 经度，度 */
    float    alt_m;        /* 高度，米 */
    float    pitch_deg;    /* 俯仰，度 */
    float    roll_deg;     /* 横滚，度 */
    float    yaw_deg;      /* 偏航，度 */
    uint32_t flags;        /* DAQ_POSE_FLAG_* */
} DaqPoseRecord;

/* ===================== 对外接口 ===================== */

/**
 * 启动位姿采集：建pose.bin并写文件头、初始化订阅服务、先起写线程，
 * 再订阅POSITION_FUSED / QUATERNION；位置异常仅记录，不筛掉原数据。SDK即刻回调时队列已有消费者。
 * @param out_dir 统一架次目录（由 main.c 创建），pose.bin 落在其下。
 * @return 0 成功，非 0 失败。
 */
int pose_capture_start(const char *out_dir);

/** 停止采集：退订 + Deinit + flush 缓冲 + 通知写线程退出 + 关闭文件。 */
void pose_capture_stop(void);

/* 位置异常由回调直接提交统一异常队列；独立日志线程写盘。 */

#ifdef __cplusplus
}
#endif

#endif /* POSE_CAPTURE_H */
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/
