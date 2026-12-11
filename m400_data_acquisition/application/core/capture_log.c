#include "capture_log.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* 四个配额组：FPV、POSE、L3、SYSTEM。HEALTH等辅助模块归SYSTEM。
 * 固定槽位预先分配，无每事件malloc。空闲链+FIFO使入队、取出都是O(1)。
 * 预留不是四个独立队列：全部按入队顺序输出，未用预留不会被其它组挤占。 */
#define GROUPS 4u
#define MESSAGE_SIZE 1536u
#define NONE (-1)
typedef struct {
    int next;
    unsigned group;
    DaqLogLevel level;
    uint64_t seq, observed_us;
    char module[24], event[64], message[MESSAGE_SIZE];
} LogRecord;
typedef struct {
    uint64_t count, first_seq, last_seq, first_us, last_us;
} Loss;
static LogRecord g_records[DAQ_LOG_CAPACITY];
/* 日志线程独占批次副本，锁外复制后即可归还原槽位，再执行文件IO。
 * 不在回调栈或每次循环的线程栈上放约52KiB数组，也不逐批malloc。
 * 除1024个队列槽位外，这32条副本也是固定内存开销。 */
static LogRecord g_batch[DAQ_LOG_BATCH_MAX];
static unsigned g_used[GROUPS], g_shared;
static Loss g_loss[GROUPS];
static int g_free, g_head = NONE, g_tail = NONE;
static pthread_mutex_t g_log_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_log_cond = PTHREAD_COND_INITIALIZER;
static pthread_t g_log_thread;
static int g_log_active, g_stopping, g_log_failed;
static uint64_t g_sequence, g_dropped_total, g_unwritten;
static FILE *g_log_fp; /* 采集期间仅日志线程访问；main只在join成功后关闭。 */
static char g_log_path[1024];
static const char *const group_names[GROUPS] = {"FPV", "POSE", "L3", "SYSTEM"};

static uint64_t log_now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}
static unsigned log_group(const char *module)
{
    for (unsigned i = 0; i < GROUPS - 1; ++i)
        if (!strcmp(module, group_names[i])) return i;
    return GROUPS - 1;
}
static int has_loss_locked(void)
{
    for (unsigned i = 0; i < GROUPS; ++i) if (g_loss[i].count) return 1;
    return 0;
}
/* 文件故障只报告一次，不把“日志写失败”再送回同一个队列递归记录。
 * 标志更新需要队列锁；文件操作始终在锁外。 */
static void log_failure(const char *operation)
{
    int saved = errno;
    pthread_mutex_lock(&g_log_mtx);
    int first = !g_log_failed;
    g_log_failed = 1;
    pthread_mutex_unlock(&g_log_mtx);
    if (first) fprintf(stderr, "capture log: %s failed (%s): %s\n",
                       operation, g_log_path, saved ? strerror(saved) : "stream error");
}
static int write_record(const LogRecord *r)
{
    static const char *const levels[] = {"WARN", "ERROR", "RECOVERED"};
    if (!g_log_fp) {
        int fd = open(g_log_path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (fd < 0) { log_failure("create"); return -1; }
        g_log_fp = fdopen(fd, "w");
        if (!g_log_fp) {
            int saved = errno; close(fd); errno = saved;
            log_failure("fdopen"); return -1;
        }
    }
    /* mono_us为写出时刻，observed_us为生产者提交证据的时刻；不是曝光/采样时间。
     * 同时发生的事件可能按另一个顺序入队，event_seq只表示队列登记顺序。 */
    uint64_t now = log_now_us();
    errno = 0;
    if (fprintf(g_log_fp,
        "mono_us=%llu clock_ok=%d event_seq=%llu observed_us=%llu observed_clock_ok=%d "
        "level=%s module=%s event=%s %s\n",
        (unsigned long long)now, now != 0, (unsigned long long)r->seq,
        (unsigned long long)r->observed_us, r->observed_us != 0,
        levels[r->level], r->module, r->event, r->message) < 0) {
        log_failure("write"); return -1;
    }
    return 0; /* 只提交C库缓冲，整批由日志线程统一fflush。 */
}
/* 只在队列锁内摘索引，不在锁内复制整批大记录。
 * 摘下的槽位尚未归还空闲链，生产者无法覆盖，因此可以安全在锁外复制。
 * 复制完成后第二次短锁归还槽位及配额；单消费者保证没有另一个取出者。
 * 返回-1表示停止且全部排空；0表示只有遗漏统计；1..32表示本批详细条数。 */
static int take_batch(Loss losses[GROUPS], int *failed)
{
    int slots[DAQ_LOG_BATCH_MAX];
    unsigned count = 0;
    pthread_mutex_lock(&g_log_mtx);
    while (g_head == NONE && !has_loss_locked() && !g_stopping)
        pthread_cond_wait(&g_log_cond, &g_log_mtx);
    if (g_head == NONE && !has_loss_locked() && g_stopping) {
        pthread_mutex_unlock(&g_log_mtx); return -1;
    }
    while (g_head != NONE && count < DAQ_LOG_BATCH_MAX) {
        slots[count++] = g_head;
        g_head = g_records[g_head].next;
    }
    if (g_head == NONE) g_tail = NONE;
    memcpy(losses, g_loss, sizeof(g_loss));
    memset(g_loss, 0, sizeof(g_loss));
    *failed = g_log_failed;
    pthread_mutex_unlock(&g_log_mtx);

    /* 每条包含较长正文，真正的数据复制放到锁外；此时只属于消费者。 */
    for (unsigned i = 0; i < count; ++i) g_batch[i] = g_records[slots[i]];
    if (count) {
        pthread_mutex_lock(&g_log_mtx);
        for (unsigned i = 0; i < count; ++i) {
            unsigned group = g_batch[i].group;
            if (g_used[group] > DAQ_LOG_RESERVED_PER_MODULE) g_shared--;
            g_used[group]--;
            g_records[slots[i]].next = g_free;
            g_free = slots[i];
        }
        pthread_mutex_unlock(&g_log_mtx);
    }
    return (int)count;
}
static void *log_thread(void *arg)
{
    (void)arg;
    for (;;) {
        Loss losses[GROUPS];
        int failed;
        int count = take_batch(losses, &failed);
        if (count < 0) break;
        /* 逐条保留证据，但不再逐条fflush。磁盘IO全程不占队列锁。
         * 不等待凑满32条；本轮只有1条时也立即处理并刷新。 */
        for (int i = 0; i < count && !failed; ++i)
            if (write_record(&g_batch[i]) != 0) failed = 1;
        for (unsigned i = 0; i < GROUPS; ++i) if (losses[i].count && !failed) {
            LogRecord gap = {0};
            gap.level = DAQ_LOG_ERROR;
            gap.seq = losses[i].first_seq; gap.observed_us = losses[i].first_us;
            snprintf(gap.module, sizeof(gap.module), "%s", group_names[i]);
            snprintf(gap.event, sizeof(gap.event), "LOG_RECORDS_DROPPED");
            snprintf(gap.message, sizeof(gap.message),
                "dropped=%llu first_event_seq=%llu last_event_seq=%llu "
                "first_us=%llu last_us=%llu reason=queue_full sequence_range_may_have_gaps=1",
                (unsigned long long)losses[i].count,
                (unsigned long long)losses[i].first_seq, (unsigned long long)losses[i].last_seq,
                (unsigned long long)losses[i].first_us, (unsigned long long)losses[i].last_us);
            if (write_record(&gap) != 0) failed = 1;
        }
        if (!failed && g_log_fp) {
            errno = 0;
            if (fflush(g_log_fp) != 0) { log_failure("batch flush"); failed = 1; }
        }
        if (failed) {
            /* 本批未成功统一刷新，无法确认哪些行已交给底层，保守计入整批。
             * 不是断言这些字节全未写入；文件可能留下部分内容，不做自动重放。 */
            pthread_mutex_lock(&g_log_mtx);
            g_unwritten += (unsigned)count;
            pthread_mutex_unlock(&g_log_mtx);
            for (unsigned i = 0; i < GROUPS; ++i) if (losses[i].count)
                fprintf(stderr, "capture log: %s lost detail records=%llu seq=%llu..%llu\n",
                    group_names[i], (unsigned long long)losses[i].count,
                    (unsigned long long)losses[i].first_seq, (unsigned long long)losses[i].last_seq);
        }
    }
    return NULL;
}
int daq_log_begin(const char *out_dir)
{
    struct stat st;
    if (!out_dir || !*out_dir) { errno = EINVAL; return -1; }
    if (stat(out_dir, &st) != 0) return -1;
    if (!S_ISDIR(st.st_mode)) { errno = ENOTDIR; return -1; }
    pthread_mutex_lock(&g_log_mtx);
    if (g_log_active) { pthread_mutex_unlock(&g_log_mtx); errno = EBUSY; return -1; }
    int n = snprintf(g_log_path, sizeof(g_log_path), "%s/capture.log", out_dir);
    if (n < 0 || (size_t)n >= sizeof(g_log_path)) {
        pthread_mutex_unlock(&g_log_mtx); errno = ENAMETOOLONG; return -1;
    }
    memset(g_used, 0, sizeof(g_used)); memset(g_loss, 0, sizeof(g_loss));
    for (unsigned i = 0; i < DAQ_LOG_CAPACITY; ++i)
        g_records[i].next = i + 1 < DAQ_LOG_CAPACITY ? (int)i + 1 : NONE;
    g_free = 0; g_head = g_tail = NONE;
    g_shared = 0; g_sequence = g_dropped_total = g_unwritten = 0;
    g_stopping = g_log_failed = 0; g_log_fp = NULL; g_log_active = 1;
    int rc = pthread_create(&g_log_thread, NULL, log_thread, NULL);
    if (rc) { g_log_active = 0; pthread_mutex_unlock(&g_log_mtx); errno = rc; return -1; }
    pthread_mutex_unlock(&g_log_mtx);
    return 0;
}
int daq_log_write(DaqLogLevel level, const char *module,
                  const char *event, const char *format, ...)
{
    LogRecord r = {0};
    va_list args;
    if ((unsigned)level > DAQ_LOG_RECOVERED || !module || !*module || !event || !*event ||
        !format || strlen(module) >= sizeof(r.module) || strlen(event) >= sizeof(r.event) ||
        strpbrk(module, "\r\n\t ") || strpbrk(event, "\r\n\t ")) { errno = EINVAL; return -1; }
    r.level = level; r.group = log_group(module); r.observed_us = log_now_us();
    strcpy(r.module, module); strcpy(r.event, event);
    /* 有界格式化发生在锁外，无磁盘IO或堆内存申请；仍有CPU开销，需要真机测量。 */
    va_start(args, format);
    int n = vsnprintf(r.message, sizeof(r.message), format, args);
    va_end(args);
    if (n < 0) return -1;
    if ((size_t)n >= sizeof(r.message)) {
        static const char marker[] = " [truncated]";
        memcpy(r.message + sizeof(r.message) - sizeof(marker), marker, sizeof(marker));
    }
    for (size_t i = 0; r.message[i]; ++i)
        if (r.message[i] == '\r' || r.message[i] == '\n') r.message[i] = ' ';
    pthread_mutex_lock(&g_log_mtx);
    if (!g_log_active || g_stopping || g_log_failed) {
        if (g_log_active) g_unwritten++;
        pthread_mutex_unlock(&g_log_mtx); errno = EIO; return -1;
    }
    r.seq = ++g_sequence;
    if (g_free == NONE || (g_used[r.group] >= DAQ_LOG_RESERVED_PER_MODULE &&
                          g_shared >= DAQ_LOG_SHARED_CAPACITY)) {
        Loss *loss = &g_loss[r.group];
        if (!loss->count) { loss->first_seq = r.seq; loss->first_us = r.observed_us; }
        loss->count++; loss->last_seq = r.seq; loss->last_us = r.observed_us;
        g_dropped_total++;
        pthread_cond_signal(&g_log_cond);
        pthread_mutex_unlock(&g_log_mtx); errno = ENOBUFS; return -1;
    }
    int slot = g_free;
    g_free = g_records[slot].next;
    r.next = NONE; g_records[slot] = r;
    if (g_tail != NONE) g_records[g_tail].next = slot; else g_head = slot;
    g_tail = slot;
    if (g_used[r.group] >= DAQ_LOG_RESERVED_PER_MODULE) g_shared++;
    g_used[r.group]++;
    pthread_cond_signal(&g_log_cond);
    pthread_mutex_unlock(&g_log_mtx);
    return 0;
}
int daq_log_end(void)
{
    pthread_mutex_lock(&g_log_mtx);
    if (!g_log_active) { pthread_mutex_unlock(&g_log_mtx); return 0; }
    g_stopping = 1;
    pthread_cond_broadcast(&g_log_cond);
    pthread_mutex_unlock(&g_log_mtx);
    int rc = pthread_join(g_log_thread, NULL);
    if (rc) {
        fprintf(stderr, "capture log: join failed=%d; session and files retained\n", rc);
        return -1;
    }
    /* 生产者必须在调用end前退出。确认消费者退出后才关闭文件及清会话。 */
    int close_bad = g_log_fp && fclose(g_log_fp) != 0;
    g_log_fp = NULL;
    pthread_mutex_lock(&g_log_mtx);
    int bad = close_bad || g_log_failed || g_unwritten || g_dropped_total;
    if (bad) fprintf(stderr, "capture log incomplete: dropped=%llu unwritten=%llu close_failed=%d\n",
        (unsigned long long)g_dropped_total, (unsigned long long)g_unwritten, close_bad);
    g_log_active = 0;
    pthread_mutex_unlock(&g_log_mtx);
    return bad ? -1 : 0;
}

int daq_log_session_open(void)
{
    pthread_mutex_lock(&g_log_mtx);
    int active = g_log_active;
    pthread_mutex_unlock(&g_log_mtx);
    return active;
}
