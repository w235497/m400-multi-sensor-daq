/**
 * @file    config.h
 * @brief   运行时配置：把「硬件挂载 + 调参类」参数收敛到一个 key=value 纯文本
 *          文件里，使用人员只改配置文件即可，无需懂代码或重编译。
 *
 * 设计要点：
 *   - main 里尽早调用 daq_config_load()（早于各采集模块 start）；
 *   - 配置文件缺失、或某项未写，一律回退内置默认值，绝不致命；
 *   - 只放运行时可调参数；磁盘格式常量（pose 记录/文件头/标志位/单位）、
 *     App 密钥（dji_sdk_app_info.h）、大缓冲尺寸（帧缓冲/收包缓冲）仍留代码，
 *     其中 timebase_offset_samples 与位姿静态缓冲容量耦合，暂保持编译期。
 *
 * 归属：公共层（core/）。capture/ 各模块在 start() 时经 daq_config_get() 读取。
 */

#ifndef CORE_CONFIG_H
#define CORE_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* ---- L3 激光雷达：硬件挂载与 MOP 订阅 ---- */
    int lidar_mount_pos;        /* 挂载 E 口：1=PAYLOAD_PORT_NO1, 2=NO2, 3=NO3；默认 2 */
    int lidar_channel_id;       /* MOP 点云订阅通道号；默认 49154 */
    int lidar_connect_retry;    /* 通道连接重试上限；默认 3 */
    int lidar_connect_wait_ms;  /* 连接/重连等待（毫秒）；默认 3000 */
    int lidar_init_retry;       /* MOP init 重试上限（M400 瞬时 0xD4）；默认 12 */

    /* ---- 位姿：位置/姿态合成 ---- */
    int pose_attitude_fresh_us; /* 姿态新鲜度窗口（微秒），超窗姿态按无效；默认 100000 */

    /* 跳变仅告警，不拦截记录。距离门限=v*dt+容差，使用实际飞控时间差。
     * 默认6m/s、3000mm面向约3m/s测试场景，需按任务速度和定位噪声调整。 */
    int pose_jump_max_speed_mps;
    int pose_jump_tolerance_mm;

    /* ---- 时基：飞机时钟 → 妙算3单调钟偏移标定 ---- */
    int timebase_jitter_limit_us; /* 抖动门槛（微秒），极差超限判定偏移不可信；默认 5000 */
} DaqConfig;

/** 返回全局配置（内置默认值；daq_config_load 后为文件覆盖值）。 */
const DaqConfig *daq_config_get(void);

/**
 * 解析 key=value 配置文件覆盖默认值。
 * 找不到文件返回 -1（调用方告警并继续用默认值）；解析出错仅跳过该行。
 * 行格式：`key = value` 或 `key=value`，`#` 开头为注释，`value` 支持十进制/十六进制。
 */
int daq_config_load(const char *path);

#ifdef __cplusplus
}
#endif

#endif /* CORE_CONFIG_H */
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/