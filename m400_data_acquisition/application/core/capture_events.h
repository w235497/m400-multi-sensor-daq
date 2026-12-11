#ifndef CORE_CAPTURE_EVENTS_H
#define CORE_CAPTURE_EVENTS_H

#include <stdint.h>
#include "h264_sps.h"

typedef enum { DAQ_EVENT_FPV, DAQ_EVENT_POSE, DAQ_EVENT_L3,
               DAQ_EVENT_SYSTEM, DAQ_EVENT_MODULE_COUNT } DaqEventModule;

/* 事件编号与名字表对应。错误逐次交给有界日志队列；统计表另保留汇总。 */
typedef enum {
    DAQ_E_OPEN, DAQ_E_HEADER, DAQ_E_VIDEO_WRITE, DAQ_E_INDEX_WRITE,
    DAQ_E_POSE_WRITE, DAQ_E_LIDAR_WRITE, DAQ_E_FLUSH, DAQ_E_CLOSE,
    DAQ_E_ALLOC, DAQ_E_QUEUE_LIMIT, DAQ_E_FRAME_LIMIT, DAQ_E_CLOCK,
    DAQ_E_INIT, DAQ_E_SUB_POSITION, DAQ_E_SUB_ATTITUDE, DAQ_E_SUB_GPS,
    DAQ_E_THREAD_CREATE, DAQ_E_THREAD_JOIN, DAQ_E_STREAM_START,
    DAQ_E_STREAM_STOP, DAQ_E_DEINIT, DAQ_E_UNSUBSCRIBE,
    DAQ_E_RECORD_START, DAQ_E_RECORD_STOP, DAQ_E_MOP_CREATE,
    DAQ_E_MOP_CONNECT, DAQ_E_MOP_CLOSED, DAQ_E_MOP_RECONNECT,
    DAQ_E_MOP_RECV, DAQ_E_MOP_CLOSE, DAQ_E_MOP_DESTROY,
    DAQ_E_THREAD_EXIT, DAQ_E_LENGTH,
    DAQ_E_GPS_QUALITY, DAQ_E_ATT_STALE, DAQ_E_TIME_SYNC,
    DAQ_E_POSITION_VALUE, DAQ_E_ATTITUDE_VALUE, DAQ_E_CLOCK_QUALITY,
    DAQ_E_TIME_INCOMPLETE, DAQ_E_TIME_REJECTED, DAQ_E_SPS_PARSE,
    DAQ_E_COUNT
} DaqEventCode;

/* 只在上一架次全部线程退出后、下一架次启动前调用。 */
void daq_events_reset(void);

/* 每线程的关联上下文；进入一个数据处理单元时设置，返回前清空。
 * seq为本地序号，不冒充设备包号或成功写盘序号。UINT64_MAX表示未知。
 * stage必须是字符串常量，或在本线程上下文清空前一直有效。
 * sensor_us是明确来源的原始时间；FPV回调没有曝光时间，填UINT64_MAX。 */
void daq_event_context(const char *stage, uint64_t seq, uint64_t sensor_us);
void daq_event_context_clear(void);
/* 同一线程在缓冲检查前登记数量；只作为异常证据，不改变容量或复制数据。 */
void daq_event_buffer_context(uint64_t current, uint64_t capacity, uint64_t incoming);
/* 文件失败额外附带调用前逻辑偏移、请求/实际字节数。偏移不是落盘保证。 */
void daq_event_io_error(DaqEventModule module, DaqEventCode code, uint64_t detail,
                        uint64_t offset, uint64_t expected, uint64_t actual);
/* 写线程提交SPS快照；内部短锁复制，异常时复制当时最新已解析参数。
 * 不表示当前切片已引用该SPS；正常更新本身不记日志。 */
void daq_event_video_parameters(const DaqVideoParameters *parameters);

/* 回调/工作线程只做有界格式化和内存入队；detail保存errno或SDK原始错误码。
 * pthread接口必须传其返回值，而不是errno。 */
void daq_event_error(DaqEventModule module, DaqEventCode code, uint64_t detail);

/* 质量条件：持续不合格满2秒才告警；合格后记录一次恢复。
 * 初始化未收齐64个时钟样本属于等待，不应登记为标定失败。 */
void daq_event_condition(DaqEventModule module, DaqEventCode code,
                         int active, uint64_t detail);

/* 仅主线程调用：检查持续质量状态并提交状态变化；通用错误此前已逐次入队。
 * final只补充重复错误汇总，不再等待主线程才提交首次错误。
 * final=1在所有采集线程结束后补充重复错误的总次数，不凭空报告正常状态。
 * 返回-1表示本轮有事件未能入队；成功入队也不等于文件已写入。 */
int daq_events_flush(int final);

/* join失败后无法证明旧线程已结束，禁止main重置共享状态并开始新架次。 */
int daq_events_stop_unsafe(void);

#endif
