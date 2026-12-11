/**
 * @file    lidar_capture.h
 * @brief   L3 激光雷达实时点云采集：经 MOP 通道 49154 订阅抽稀实时点云，
 *          每个到达包打 CLOCK_MONOTONIC 到达时间戳后落盘。
 *
 * 产物（落在 main.c 传入的统一架次目录 out_dir 下）：
 *   pcsub_mission.bin : 顺序记录，每条 =
 *       [8B arrival_monotonic_us][4B payload_len][payload_len 字节原始点云包]
 *
 *   arrival_monotonic_us = 点云包抵达妙算3 的 CLOCK_MONOTONIC 微秒时刻，
 *   与 FPV 的 first_time_us、位姿的 timestamp_us 同属妙算3单调钟，
 *   **可直接用于多模态时间对齐**——不再像老项目那样需要做传感器时钟 offset 标定，
 *   也不再额外输出 pcsub_index.csv（时间戳已内嵌包头）。
 *
 * 设计要点：
 *   - MOP 是阻塞式拉取（非回调，非 FPV 那种高频回调推送），单接收线程顺序收包落盘即可；
 *   - 订阅前提：L3 必须先进入点云录制态（DjiCameraManager_StartRecordPointCloud），
 *     否则 MOP 通道无流——该调用在 start 内完成，stop 时对应 StopRecordPointCloud；
 *   - 原始点云包 payload_len 字节原样保留（含 DJI packed 包头 flag/seq/传感器时戳/
 *     dataByte + 两段 CRC + 16 字节一个点），离线解析与老项目工具口径一致。
 *
 * 归属：采集层（capture/）。本模块只负责 L3 一路的订阅与落盘，
 *   不参与跨路的时间对齐与融合（那属于 fusion/ 层的职责）。
 */

#ifndef LIDAR_CAPTURE_H
#define LIDAR_CAPTURE_H

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 L3 点云采集：Init 相机/MOP 模块、StartRecordPointCloud、建 pcsub_mission.bin、
 * 起接收线程（创建+连接 MOP 通道 49154 + 收包落盘均在线程内完成）。
 * @param out_dir 统一架次目录（由 main.c 创建），pcsub_mission.bin 落在其下。
 * @return 0 成功，非 0 失败（L3 依赖 SD 卡与飞机侧服务，失败属可选非致命，
 *         调用方可只告警并继续 FPV + 位姿采集）。 */
int lidar_capture_start(const char *out_dir);

/* 停止采集：收接收线程 -> Close/Destroy 通道 -> StopRecordPointCloud ->
 * 关闭文件。失败启动时（未开始）直接返回。 */
void lidar_capture_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_CAPTURE_H */
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/