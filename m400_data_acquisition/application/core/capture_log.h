#ifndef CORE_CAPTURE_LOG_H
#define CORE_CAPTURE_LOG_H
#include <stdint.h>

/* 只记录异常、恢复及日志遗漏；正常数据不会逐条写日志。 */
typedef enum { DAQ_LOG_WARNING, DAQ_LOG_ERROR, DAQ_LOG_RECOVERED } DaqLogLevel;
#define DAQ_LOG_CAPACITY 1024u
#define DAQ_LOG_RESERVED_PER_MODULE 128u
#define DAQ_LOG_SHARED_CAPACITY 512u
#define DAQ_LOG_BATCH_MAX 32u /* 每次最多取32条，有几条就处理几条，不等凑满。 */

/* 主线程开始会话：验证目录、清空队列、创建日志线程。尚不创建capture.log。
 * 线程创建失败返回-1；上次线程未确认退出时禁止开始新会话。 */
int daq_log_begin(const char *out_dir);
/* 任意生产者可调用：有界格式化、复制证据、短暂加锁入队、通知消费者。
 * 不执行文件IO，不等待空位；返回0只代表成功入队，不代表已经写盘。
 * 满时返回-1/ENOBUFS并统计遗漏；字符串在返回前已复制，不能传原始视频载荷。
 * 每条自动保存observed_us（提交时刻）和event_seq。传感器时间另写字段。 */
int daq_log_write(DaqLogLevel level, const char *module,
                  const char *event, const char *format, ...);
/* 主线程必须先停完采集生产者，再关入口、通知退出、join、关闭文件。
 * 有遗漏或文件失败时返回-1；join失败保留会话和资源，禁止覆盖重启。 */
int daq_log_end(void);
/* 主线程在新架次前检查：join失败留下的会话不能被重置覆盖。 */
int daq_log_session_open(void);
#endif
