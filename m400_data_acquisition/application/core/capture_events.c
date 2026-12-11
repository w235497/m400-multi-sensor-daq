#include "capture_events.h"
#include "capture_log.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

typedef struct {
    uint64_t count, reported_count, first_us, last_us, first_detail, last_detail;
    int condition, active, condition_logged;
    uint64_t since_us;
} EventState;

/* 固定大小的事件表不随异常次数增长，不会因日志队列积压耗尽内存。
 * 锁内没有文件操作；质量条件和明确错误使用不同的事件编号。 */
static EventState g_events[DAQ_EVENT_MODULE_COUNT][DAQ_E_COUNT];
static pthread_mutex_t g_event_mtx = PTHREAD_MUTEX_INITIALIZER;
static const char *const modules[] = {"FPV", "POSE", "L3", "SYSTEM"};
static const char *const codes[] = {
    "OPEN_FAILED", "HEADER_WRITE_FAILED", "VIDEO_WRITE_FAILED", "INDEX_WRITE_FAILED",
    "POSE_WRITE_FAILED", "LIDAR_WRITE_FAILED", "FLUSH_FAILED", "CLOSE_FAILED",
    "ALLOC_FAILED", "QUEUE_LIMIT", "FRAME_LIMIT", "CLOCK_READ_FAILED",
    "INIT_FAILED", "SUB_POSITION_FAILED", "SUB_ATTITUDE_FAILED", "SUB_GPS_FAILED",
    "THREAD_CREATE_FAILED", "THREAD_JOIN_FAILED", "STREAM_START_FAILED",
    "STREAM_STOP_FAILED", "DEINIT_FAILED", "UNSUBSCRIBE_FAILED",
    "RECORD_START_FAILED", "RECORD_STOP_FAILED", "MOP_CREATE_FAILED",
    "MOP_CONNECT_FAILED", "MOP_CONNECTION_CLOSED", "MOP_RECONNECT_FAILED",
    "MOP_RECEIVE_FAILED", "MOP_CLOSE_FAILED", "MOP_DESTROY_FAILED",
    "THREAD_EXIT_UNEXPECTED", "INVALID_LENGTH",
    "GPS_QUALITY_BAD", "ATTITUDE_STALE", "TIME_SYNC_UNAVAILABLE",
    "POSITION_VALUE_INVALID", "ATTITUDE_VALUE_INVALID", "CLOCK_READ_UNAVAILABLE",
    "TIME_CALIBRATION_INCOMPLETE", "TIME_CALIBRATION_REJECTED", "SPS_PARSE_FAILED"
};
/* 编译期检查编号与文字一一对应，新增事件时不能漏改名字表。 */
typedef char EventNamesMatch[(sizeof(codes) / sizeof(codes[0]) == DAQ_E_COUNT) ? 1 : -1];

static uint64_t event_now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static int valid(DaqEventModule module, DaqEventCode code)
{
    return (unsigned)module < DAQ_EVENT_MODULE_COUNT && (unsigned)code < DAQ_E_COUNT;
}

void daq_events_reset(void)
{
    pthread_mutex_lock(&g_event_mtx);
    memset(g_events, 0, sizeof(g_events));
    pthread_mutex_unlock(&g_event_mtx);
}

/* 线程局部上下文避免FPV、位置、点云同时处理时互相覆盖数据序号。
 * GNU99目标支持__thread；无动态分配，不把另一个线程的记录关联到本事件。 */
static __thread struct {
    const char *stage;
    uint64_t seq, sensor_us;
    int buffer_valid;
    uint64_t buffer_current, buffer_capacity, buffer_incoming;
} g_context;
static DaqVideoParameters g_video_parameters;

void daq_event_context(const char *stage, uint64_t seq, uint64_t sensor_us)
{
    memset(&g_context, 0, sizeof(g_context));
    g_context.stage = stage; g_context.seq = seq; g_context.sensor_us = sensor_us;
}
void daq_event_buffer_context(uint64_t current, uint64_t capacity, uint64_t incoming)
{
    g_context.buffer_valid = 1; g_context.buffer_current = current;
    g_context.buffer_capacity = capacity; g_context.buffer_incoming = incoming;
}
void daq_event_context_clear(void)
{
    memset(&g_context, 0, sizeof(g_context));
}
void daq_event_video_parameters(const DaqVideoParameters *parameters)
{
    pthread_mutex_lock(&g_event_mtx);
    if (parameters) g_video_parameters = *parameters;
    else memset(&g_video_parameters, 0, sizeof(g_video_parameters));
    pthread_mutex_unlock(&g_event_mtx);
}
static void submit_error(DaqEventModule module, DaqEventCode code, uint64_t detail,
                          uint64_t offset, uint64_t expected, uint64_t actual)
{
    uint64_t now = event_now_us();
    DaqVideoParameters video = {0};
    if (!valid(module, code)) return;
    pthread_mutex_lock(&g_event_mtx);
    EventState *s = &g_events[module][code];
    if (s->count == 0) { s->first_us = now; s->first_detail = detail; }
    s->count++; s->last_us = now; s->last_detail = detail;
    if (module == DAQ_EVENT_FPV) video = g_video_parameters;
    pthread_mutex_unlock(&g_event_mtx);
    /* 日志锁与事件锁不嵌套。UINT64_MAX字段在文件中写数值并带valid标志。
     * 错误若因队列满未入队，capture_log独立累计遗漏，统计表仍保留总次数。 */
    daq_log_write(DAQ_LOG_ERROR, modules[module], codes[code],
        "failure_us=%llu detail=0x%llX stage=%s data_seq_valid=%d data_seq=%llu "
        "sensor_time_valid=%d sensor_us=%llu file_offset_valid=%d file_offset=%llu "
        "io_counts_valid=%d expected_bytes=%llu actual_bytes=%llu "
        "sps_valid=%u sps_version=%u sps_id=%u width=%u height=%u profile_idc=%u level_idc=%u "
        "sps_source_us=%llu sps_chunk_seq=%llu sps_stream_offset=%llu "
        "sps_binding=latest_parsed_not_confirmed_active "
        "buffer_counts_valid=%d buffer_current=%llu buffer_capacity=%llu buffer_incoming=%llu",
        (unsigned long long)now, (unsigned long long)detail,
        g_context.stage ? g_context.stage : "lifecycle",
        g_context.stage && g_context.seq != UINT64_MAX,
        (unsigned long long)(g_context.stage ? g_context.seq : UINT64_MAX),
        g_context.stage && g_context.sensor_us != UINT64_MAX,
        (unsigned long long)(g_context.stage ? g_context.sensor_us : UINT64_MAX),
        offset != UINT64_MAX, (unsigned long long)offset,
        expected != UINT64_MAX, (unsigned long long)expected, (unsigned long long)actual,
        video.valid, video.version, video.sps_id, video.width, video.height,
        video.profile_idc, video.level_idc, (unsigned long long)video.source_us,
        (unsigned long long)video.chunk_seq, (unsigned long long)video.stream_offset,
        g_context.buffer_valid, (unsigned long long)g_context.buffer_current,
        (unsigned long long)g_context.buffer_capacity, (unsigned long long)g_context.buffer_incoming);
}
void daq_event_error(DaqEventModule module, DaqEventCode code, uint64_t detail)
{
    submit_error(module, code, detail, UINT64_MAX, UINT64_MAX, UINT64_MAX);
}
void daq_event_io_error(DaqEventModule module, DaqEventCode code, uint64_t detail,
                        uint64_t offset, uint64_t expected, uint64_t actual)
{
    submit_error(module, code, detail, offset, expected, actual);
}

void daq_event_condition(DaqEventModule module, DaqEventCode code,
                         int active, uint64_t detail)
{
    uint64_t now = event_now_us();
    if (!valid(module, code)) return;
    pthread_mutex_lock(&g_event_mtx);
    EventState *s = &g_events[module][code];
    s->condition = 1;
    if (active && (!s->active || !s->since_us)) s->since_us = now;
    s->active = !!active;
    s->last_detail = detail;
    pthread_mutex_unlock(&g_event_mtx);
}

int daq_events_flush(int final)
{
    int result = 0;
    uint64_t now = event_now_us();
    for (unsigned m = 0; m < DAQ_EVENT_MODULE_COUNT; ++m) {
        for (unsigned c = 0; c < DAQ_E_COUNT; ++c) {
            EventState copy;
            int emit = 0;
            DaqLogLevel level = DAQ_LOG_ERROR;
            pthread_mutex_lock(&g_event_mtx);
            EventState *s = &g_events[m][c];
            if (s->condition) {
                /* 没有可用时钟时不计算持续时长，不把时间下溢当作质量异常。 */
                if (s->active && !s->condition_logged && s->since_us &&
                    now >= s->since_us && now - s->since_us >= 2000000ULL) {
                    emit = 1; level = DAQ_LOG_WARNING; s->condition_logged = 1;
                } else if (!s->active && s->condition_logged) {
                    emit = 1; level = DAQ_LOG_RECOVERED; s->condition_logged = 0;
                }
            } else if (s->count && (final && s->count > 1 && s->count != s->reported_count)) {
                /* 每次错误已提交；仅收尾输出重复错误的总次数。 */
                emit = 1; s->reported_count = s->count;
            }
            copy = *s;
            pthread_mutex_unlock(&g_event_mtx);
            if (!emit) continue;
            /* 此处仅main执行，回调不输出终端或磁盘。 */
            fprintf(stderr, "capture event: %s %s level=%d count=%llu detail=0x%llX\n",
                    modules[m], codes[c], (int)level,
                    (unsigned long long)copy.count,
                    (unsigned long long)copy.last_detail);
            if (daq_log_write(level, modules[m], codes[c],
                    "count=%llu active=%d first_us=%llu last_us=%llu "
                    "first_detail=0x%llX last_detail=0x%llX since_us=%llu summary=%d",
                    (unsigned long long)copy.count, copy.active,
                    (unsigned long long)copy.first_us, (unsigned long long)copy.last_us,
                    (unsigned long long)copy.first_detail, (unsigned long long)copy.last_detail,
                    (unsigned long long)copy.since_us, final) != 0) result = -1;
        }
    }
    return result;
}

int daq_events_stop_unsafe(void)
{
    int unsafe = 0;
    pthread_mutex_lock(&g_event_mtx);
    for (unsigned m = 0; m < DAQ_EVENT_MODULE_COUNT; ++m)
        if (g_events[m][DAQ_E_THREAD_JOIN].count) unsafe = 1;
    pthread_mutex_unlock(&g_event_mtx);
    return unsafe;
}
