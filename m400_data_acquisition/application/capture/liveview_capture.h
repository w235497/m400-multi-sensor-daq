/**
 * @file    liveview_capture.h
 * @brief   FPV 视频实时采集：H264 裸流 + 帧级时间戳索引。
 *
 * 产物（落在 main.c 传入的统一架次目录 out_dir 下）：
 *   video.h264  : 连续 H264 裸流（可直接喂 ffmpeg 转帧）
 *   frames.csv  : 实时增写的帧级索引，一行一帧，列为
 *                 frame_seq, first_time_us, byte_offset, byte_len, keyframe
 *
 * 设计要点：
 *   - SDK H264 回调是高频且不可阻塞的上下文，回调只打单调钟时间戳并入队；
 *   - 由独立写线程顺序消费，边写裸流边按 NAL 起始码切帧、实时产出帧时间戳；
 *   - 帧时间戳 = 该帧首字节到达回调的 CLOCK_MONOTONIC 微秒时刻（即 first_time_us）。
 *
 * 归属：采集层（capture/）。本模块只负责 FPV 一路数据的订阅与落盘，
 *   不参与跨路的时间对齐与融合（那属于 fusion/ 层的职责）。
 */

#ifndef LIVEVIEW_CAPTURE_H
#define LIVEVIEW_CAPTURE_H

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 FPV 采集：开裸流/索引文件、Init liveview、起写线程。
 * @param out_dir 统一架次目录（由 main.c 创建），video.h264 与 frames.csv 落在其下。
 * 返回 0 成功，非 0 失败。 */
int liveview_capture_start(const char *out_dir);

/* 停止采集：停流 + Deinit + 通知写线程退出并 flush 最后数据 + 关闭文件。 */
void liveview_capture_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* LIVEVIEW_CAPTURE_H */
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/