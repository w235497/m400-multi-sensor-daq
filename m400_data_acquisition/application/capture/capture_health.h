#ifndef CORE_CAPTURE_HEALTH_H
#define CORE_CAPTURE_HEALTH_H

#include <stdint.h>

/* 分别监测四种接收事件。 */
typedef enum {
    DAQ_HEALTH_FPV = 0,       /* 视频数据块 */
    DAQ_HEALTH_POSITION,      /* 飞控位置 */
    DAQ_HEALTH_ATTITUDE,      /* 飞控姿态 */
    DAQ_HEALTH_LIDAR,         /* 点云数据包 */
    DAQ_HEALTH_COUNT
} DaqHealthChannel;

/* 某一路接收状态的快照，不代表数据质量或写盘成功。 */
typedef struct {
    int enabled;                  /* 是否正在监测这一路 */
    int received;                 /* 开始监测后是否收到过数据 */

    uint64_t watch_start_us;      /* 开始监测的本地单调钟时间 (用于判断启动后一直没有数据)*/
    uint64_t last_receive_us;     /* 最近接收事件的本地单调钟时间（用于判断原本有数据，后来断流） */
    uint64_t receive_count;       /* 接收事件次数，不是文件记录数 */
} DaqHealthSnapshot;

/* 新架次开始前重置；调用时，上一架次回调和线程必须已停止。 */
void daq_health_reset(void);

/* 在开启本路数据源之前调用，开始监测。 */
void daq_health_watch(DaqHealthChannel channel, uint64_t now_us);

/* 每次收到数据时调用，只更新内存，不写日志。 */
void daq_health_note_receive(DaqHealthChannel channel, uint64_t now_us);

/* 正常停止时关闭监测，避免把主动停止误报为断流。 */
void daq_health_unwatch(DaqHealthChannel channel);

/* 取得状态副本；成功返回0，参数错误返回-1。 */
int daq_health_snapshot(DaqHealthChannel channel,
                       DaqHealthSnapshot *out);

#endif
