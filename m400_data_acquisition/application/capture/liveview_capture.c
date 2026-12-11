/**
 * @file    liveview_capture.c
 * @brief   FPV 实时采集实现：DjiLiveview 拉流 -> 回调入队 -> 写线程实时切帧落盘。
 *
 * 数据流：
 *   飞机 FPV -> USB bulk -> DjiLiveview_StartH264Stream -> h264_callback
 *       (回调线程，只打单调钟时间戳 + 入队，绝不写盘)
 *       -> 队列 -> writer_thread (唯一写盘者)
 *           逐字节扫 NAL 起始码切帧 -> fwrite(video.h264) + append(frames.csv)
 *
 * 归属：采集层（capture/）。后续加 lidar/pose 时，队列与写线程会抽到
 *   core/event_queue 复用；本文件届时只保留 FPV 相关的订阅逻辑。
 */

#include <dji_liveview.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "liveview_capture.h"
#include "capture_health.h"
#include "core/capture_events.h"
#include "core/capture_io.h"
#include <errno.h>

/* 配置 --------------------------------------------------------------------*/
#define DAQ_LIVEVIEW_POSITION  DJI_LIVEVIEW_CAMERA_POSITION_FPV   /* = 7 */
#define DAQ_LIVEVIEW_SOURCE    DJI_LIVEVIEW_CAMERA_SOURCE_DEFAULT /* = 0 必须默认源 */
#define VIDEO_QUEUE_MAX_BYTES (64u * 1024u * 1024u) /* 积压超过64MiB即判本路不完整 */
/* 拼接缓存与待写队列是两种独立资源：队列仍限制64MiB，不随帧缓存扩容。
 * 拼接缓存初始8MiB，需要时按8 -> 16 -> 32MiB增长，32MiB为本版暂定硬上限。
 * 当前NAL切分未保证一个缓存单元就是完整解码帧；边界识别异常也可能撑大缓存。
 * 因此上限限制的是当前拼接单元，不保证每个真实视频帧都能被正确识别。 */
#define FRAME_INITIAL_BYTES (8u * 1024u * 1024u)
#define FRAME_MAX_BYTES     (32u * 1024u * 1024u)

/* 队列节点：一个 H264 回调块 --------------------------------------------------*/
typedef struct chunk_node {
    uint8_t *data;
    uint32_t len;
    uint64_t ts;                 /* 到达单调钟微秒 */
    uint64_t seq;                /* 本地回调序号，不是解码帧序号 */
    struct chunk_node *next;
} chunk_node;

/* 队列 ----------------------------------------------------------------------*/
static struct {
    chunk_node *head;
    chunk_node *tail;
    pthread_mutex_t mtx;
    pthread_cond_t cond;
    int stopped;
    int failed;                 /* 锁内访问：发生丢块/写入失败后，不再接收新块 */
    size_t queued_bytes;
} g_q = { .mtx = PTHREAD_MUTEX_INITIALIZER,
          .cond = PTHREAD_COND_INITIALIZER, .stopped = 1 };

/* 收尾闸门 + 写线程 -----------------------------------------------------------*/
/* 启停由main串行调用；失败标志由队列锁保护，不用volatile代替互斥。 */
static int g_session_open, g_liveview_inited, g_stream_attempted;
static int g_output_failed;      /* 仅writer更新，main在join后查看 */
static pthread_t g_writer;
static int g_writer_started = 0;

/* 写线程独占状态（单线程，无需锁）-----------------------------------------------*/
static FILE *g_fp_h264 = NULL;
static FILE *g_fp_csv = NULL;
static char g_out_dir[128];

/* 由start在线程启动前建立，采集期间仅writer可扩容/访问；
 * stop必须join成功后才释放，不能在writer仍可能访问时更换或释放内存。 */
static uint8_t *g_frame_buf = NULL;
static size_t  g_frame_capacity = 0; /* 已分配容量；与当前有效长度g_frame_len不同 */
static size_t   g_frame_len = 0;
static uint64_t g_frame_first_ts = 0;
static int      g_frame_has_vcl = 0;
static int      g_frame_had_idr = 0;
static uint64_t g_frame_offset = 0;   /* 当前在 video.h264 中的累计字节偏移 */
static uint32_t g_frame_seq = 0;
static uint64_t g_callback_seq; /* 队列锁保护；包含没能入队的有效回调尝试。 */
static uint64_t g_input_offset; /* writer已扫描的原始输入字节数，不等于落盘偏移。 */

/* SPS旁路观察器与原来的NAL切分状态独立，不改动video.h264/frames.csv布局。
 * 最多缓存4096字节SPS。其它NAL只识别边界，不缓存整帧；跨回调保留状态。 */
static struct {
    uint8_t nal[DAQ_SPS_MAX_BYTES];
    size_t len;
    unsigned zeros, need_header, collecting, oversized;
    uint64_t source_us, chunk_seq, stream_offset;
    DaqVideoParameters latest;
} g_sps;

static void sps_finish(void)
{
    if (!g_sps.collecting) return;
    DaqVideoParameters parsed;
    int bad = g_sps.oversized || daq_h264_parse_sps(g_sps.nal, g_sps.len, &parsed) != 0;
    if (bad) {
        /* 新SPS不可信时不能悄悄沿用旧值并声称参数仍确定。原视频继续保存。 */
        unsigned old_version = g_sps.latest.version;
        memset(&g_sps.latest, 0, sizeof(g_sps.latest));
        g_sps.latest.version = old_version;
        g_sps.latest.source_us = g_sps.source_us;
        g_sps.latest.chunk_seq = g_sps.chunk_seq;
        g_sps.latest.stream_offset = g_sps.stream_offset;
        daq_event_video_parameters(&g_sps.latest);
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_SPS_PARSE, g_sps.len);
    } else {
        unsigned version = g_sps.latest.version;
        if (!g_sps.latest.valid || parsed.sps_id != g_sps.latest.sps_id ||
            parsed.width != g_sps.latest.width || parsed.height != g_sps.latest.height ||
            parsed.profile_idc != g_sps.latest.profile_idc || parsed.level_idc != g_sps.latest.level_idc)
            version++;
        parsed.version = version; parsed.source_us = g_sps.source_us;
        parsed.chunk_seq = g_sps.chunk_seq; parsed.stream_offset = g_sps.stream_offset;
        g_sps.latest = parsed;
        daq_event_video_parameters(&parsed);
    }
    g_sps.collecting = 0;
}
static void sps_payload_byte(uint8_t b)
{
    if (!g_sps.collecting) return;
    if (g_sps.len < sizeof(g_sps.nal)) g_sps.nal[g_sps.len++] = b;
    else g_sps.oversized = 1;
}
static void sps_observe_byte(uint8_t b, uint64_t ts, uint64_t seq)
{
    if (g_sps.need_header) {
        g_sps.need_header = 0;
        g_sps.collecting = (b & 31u) == 7u;
        g_sps.len = g_sps.oversized = 0;
        g_sps.source_us = ts; g_sps.chunk_seq = seq; g_sps.stream_offset = g_input_offset;
        sps_payload_byte(b);
        return;
    }
    if (b == 0) {
        /* 饱和计数避免恶意零流溢出；超长零序列也不会产生无界循环。 */
        if (g_sps.zeros <= DAQ_SPS_MAX_BYTES) g_sps.zeros++;
        else if (g_sps.collecting) g_sps.oversized = 1;
        return;
    }
    if (b == 1 && g_sps.zeros >= 2) {
        sps_finish();
        g_sps.zeros = 0; g_sps.need_header = 1;
        return;
    }
    for (unsigned i = 0; i < g_sps.zeros; ++i) sps_payload_byte(0);
    g_sps.zeros = 0;
    sps_payload_byte(b);
}

/* NAL 起始码检测状态（跨回调块保持）--------------------------------------------*/
static uint8_t  g_sc[4];               /* start code 候选缓冲 (00 00 01 / 00 00 00 01) */
static int      g_sc_n = 0;
static int      g_need_hdr = 0;        /* 已识别 start code，等待下一个字节(header) */
static uint64_t g_sc_ts = 0;           /* start code 首字节到达时刻 */

/* 时钟 ----------------------------------------------------------------------*/
static uint64_t mono_us(void)
{
    struct timespec ts;
    /* 失败时返回0，不能继续使用未取得的时间。 */
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (uint64_t) ts.tv_sec * 1000000ULL + (uint64_t) ts.tv_nsec / 1000ULL;
}

/* 接收字节丢失后，后续拼接将制造伪连续流。
 * 关闭接收入口、唤醒writer，已有节点仍会被释放；SDK资源由main的stop收尾。 */
static void video_abort(void)
{
    pthread_mutex_lock(&g_q.mtx);
    g_q.failed = 1;
    g_q.stopped = 1;
    pthread_cond_broadcast(&g_q.cond);
    pthread_mutex_unlock(&g_q.mtx);
}

/* 帧缓冲 --------------------------------------------------------------------*/
/* 确保拼接缓存至少容纳needed字节，成功返回0。
 * realloc可能原地扩展，也可能分配新区域并保留已有字节，调用者不依赖是否搬迁。
 * 正常扩容不记异常日志；失败时保留旧指针、容量和字节，交给停止流程释放。
 * 禁止直接g_frame_buf = realloc(...)，否则失败返回NULL会丢失旧内存地址。 */
static int frame_reserve(size_t needed)
{
    size_t capacity;
    uint8_t *new_buf;
    daq_event_buffer_context(g_frame_len, g_frame_capacity,
        needed >= g_frame_len ? needed - g_frame_len : 0);
    if (needed > FRAME_MAX_BYTES) {
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_FRAME_LIMIT, needed);
        return -1;
    }
    if (needed <= g_frame_capacity) return 0;
    capacity = g_frame_capacity ? g_frame_capacity : FRAME_INITIAL_BYTES;
    while (capacity < needed) {
        /* 先判断再翻倍，避免乘法溢出，并确保扩容不会越过硬上限。 */
        capacity = capacity > FRAME_MAX_BYTES / 2 ? FRAME_MAX_BYTES : capacity * 2;
    }
    new_buf = realloc(g_frame_buf, capacity);
    if (!new_buf) {
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_ALLOC, ENOMEM);
        return -1;
    }
    /* 仅成功后提交新地址和容量；旧有效长度、首时间戳都不因扩容变化。 */
    g_frame_buf = new_buf;
    g_frame_capacity = capacity;
    return 0;
}

/* 仅在writer不存在或已经join成功后调用；start失败也共用此清理。
 * NULL/0使下一次start重新分配初始容量，不跨架次持有最大帧缓存。 */
static void frame_release(void)
{
    free(g_frame_buf);
    g_frame_buf = NULL;
    g_frame_capacity = 0;
    g_frame_len = 0;
    g_frame_first_ts = 0;
    g_frame_has_vcl = g_frame_had_idr = 0;
}

static void frame_append(const uint8_t *p, size_t n, uint64_t ts)
{
    if (g_output_failed || n == 0) return;
    /* 只有异常路径才登记证据，正常逐字节追加不做日志格式化。 */
    /* 先检查内部状态，再用减法检查总容量；不先算g_frame_len+n，
     * 因为恶意/异常长度可能让size_t加法回绕，绕过普通的大小判断。 */
    if (!p || g_frame_capacity > FRAME_MAX_BYTES ||
        g_frame_len > g_frame_capacity || (g_frame_capacity && !g_frame_buf) ||
        n > FRAME_MAX_BYTES - g_frame_len) {
        daq_event_buffer_context(g_frame_len, g_frame_capacity, n);
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_FRAME_LIMIT, n);
        g_output_failed = 1;
        video_abort();
        return;
    }
    /* 空间不足先尝试扩容。只有超硬上限或分配失败才结束本路录制，
     * 不丢掉本块后继续追加后续字节，避免伪造连续完整的视频流。 */
    if (g_frame_len + n > g_frame_capacity && frame_reserve(g_frame_len + n) != 0) {
        g_output_failed = 1;
        video_abort();
        return;
    }
    if (g_frame_len == 0) g_frame_first_ts = ts;
    memcpy(g_frame_buf + g_frame_len, p, n);
    g_frame_len += n;
}

static void flush_frame(void)
{
    if (g_output_failed || g_frame_len == 0) return;
    daq_event_buffer_context(g_frame_len, g_frame_capacity, 0);
    /* 视频和索引不是原子事务：任一失败都判本路不完整，不再写后续帧。
     * 先写视频再写索引，只在两份内容均写出并刷新后更新完成计数。 */
    int bad = daq_file_write(g_fp_h264, g_frame_buf, g_frame_len,
                              DAQ_EVENT_FPV, DAQ_E_VIDEO_WRITE);
    if (!bad) {
        off_t index_offset = ftello(g_fp_csv);
        errno = 0;
        if (fprintf(g_fp_csv, "%u,%llu,%llu,%zu,%d\n",
                    g_frame_seq, (unsigned long long)g_frame_first_ts,
                    (unsigned long long)g_frame_offset, g_frame_len, g_frame_had_idr) < 0) {
            daq_event_io_error(DAQ_EVENT_FPV, DAQ_E_INDEX_WRITE, errno ? (unsigned)errno : EIO,
                               index_offset < 0 ? UINT64_MAX : (uint64_t)index_offset,
                               UINT64_MAX, UINT64_MAX);
            bad = -1;
        }
    }
    if (!bad && daq_file_flush(g_fp_h264, DAQ_EVENT_FPV) != 0) bad = -1;
    if (!bad && daq_file_flush(g_fp_csv, DAQ_EVENT_FPV) != 0) bad = -1;
    if (bad) { g_output_failed = 1; video_abort(); return; }
    g_frame_seq++;
    g_frame_offset += g_frame_len;
    g_frame_len = 0;
    /* flush只清有效长度，保留已扩大的容量供下一单元复用，避免反复申请/搬迁。 */
    g_frame_has_vcl = 0;
    g_frame_had_idr = 0;
}

/* NAL 起始码逐字节状态机：跨 chunk 安全，start code 与 header 归"新帧" ---------*/
static void process_byte(uint8_t b, uint64_t ts)
{
    if (g_need_hdr) {
        int t = b & 0x1F;              /* NAL header 低 5 位 = nal_unit_type */
        g_need_hdr = 0;

        if (t >= 1 && t <= 5) {        /* VCL slice：新的一帧开始 */
            if (g_frame_has_vcl) {
                flush_frame();         /* 上一帧收齐，落盘 */
            }
            g_frame_has_vcl = 1;
            g_frame_had_idr = (t == 5);
        }
        /* start code + header 一起作为新 NAL 的开头写入 */
        frame_append(g_sc, (size_t) g_sc_n, g_sc_ts);
        frame_append(&b, 1, ts);
        g_sc_n = 0;
        return;
    }

    if (b == 0x00) {
        if (g_sc_n < 3) {
            if (g_sc_n == 0) g_sc_ts = ts;
            g_sc[g_sc_n++] = b;
        } else {
            /* 连续 0 超过 start code 前缀（正常 H264 不会出现），转普通数据 */
            frame_append(g_sc, (size_t) g_sc_n, g_sc_ts);
            g_sc_n = 0;
            frame_append(&b, 1, ts);
        }
        return;
    }

    if (b == 0x01 && g_sc_n >= 2) {    /* 00 00 01 或 00 00 00 01 */
        g_sc[g_sc_n++] = b;            /* start code 完整 */
        g_need_hdr = 1;
        return;
    }

    /* 普通字节：先把此前缓存的 0 序列（若有）写回，再写本字节 */
    frame_append(g_sc, (size_t) g_sc_n, g_sc_ts);
    g_sc_n = 0;
    frame_append(&b, 1, ts);
}

/* 队列操作 ------------------------------------------------------------------*/
static void push_chunk(const uint8_t *buf, uint32_t len, uint64_t ts, uint64_t seq)
{
    chunk_node *n;
    /* 时间已在外部读取；此锁不改变已取得的接收时间。
     * 分配和复制在队列锁内完成，确保限额检查与入队是一个整体。 */
    pthread_mutex_lock(&g_q.mtx);
    if (g_q.stopped) { pthread_mutex_unlock(&g_q.mtx); return; }
    if ((size_t)len > VIDEO_QUEUE_MAX_BYTES ||
        g_q.queued_bytes > VIDEO_QUEUE_MAX_BYTES - (size_t)len) {
        daq_event_buffer_context(g_q.queued_bytes, VIDEO_QUEUE_MAX_BYTES, len);
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_QUEUE_LIMIT, g_q.queued_bytes);
        g_q.failed = g_q.stopped = 1;
        pthread_cond_broadcast(&g_q.cond);
        pthread_mutex_unlock(&g_q.mtx);
        return;
    }

    n = malloc(sizeof(*n));
    if (n) n->data = malloc(len);
    if (!n || !n->data) {
        daq_event_buffer_context(g_q.queued_bytes, VIDEO_QUEUE_MAX_BYTES, len);
        free(n);
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_ALLOC, ENOMEM);
        g_q.failed = g_q.stopped = 1;
        pthread_cond_broadcast(&g_q.cond);
        pthread_mutex_unlock(&g_q.mtx);
        return;
    }
    memcpy(n->data, buf, len);
    n->len = len; n->ts = ts; n->seq = seq; n->next = NULL;
    if (g_q.tail) g_q.tail->next = n;
    else g_q.head = n;
    g_q.tail = n;
    g_q.queued_bytes += len;
    pthread_cond_signal(&g_q.cond);
    pthread_mutex_unlock(&g_q.mtx);
}

static chunk_node *pop_chunk(void)
{
    pthread_mutex_lock(&g_q.mtx);
    while (!g_q.head && !g_q.stopped) {
        pthread_cond_wait(&g_q.cond, &g_q.mtx);
    }
    chunk_node *n = g_q.head;
    if (n) {
        g_q.head = n->next;
        if (!g_q.head) g_q.tail = NULL;
        g_q.queued_bytes -= n->len;
    }
    pthread_mutex_unlock(&g_q.mtx);
    return n;                          /* NULL = 停止且队列空 */
}

/* 回调（在 SDK 回调线程，只入队，绝不写盘）--------------------------------------*/
static void h264_callback(E_DjiLiveViewCameraPosition position,
                          const uint8_t *buf, uint32_t len)
{
    uint64_t receive_us;

    (void) position;
    pthread_mutex_lock(&g_q.mtx);
    int stopped = g_q.stopped;
    uint64_t seq = stopped ? 0 : g_callback_seq++;
    pthread_mutex_unlock(&g_q.mtx);
    if (stopped) return;
    daq_event_context("video_callback", seq, UINT64_MAX);
    if (!buf || len == 0) {
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_LENGTH, len);
        if (!buf && len) video_abort(); /* 声称有字节却无载荷，不能伪造后续连续流。 */
        daq_event_context_clear(); return;
    }

    /* 只读取一次时间，监测与原来的视频入队共用这个时间。 */
    receive_us = mono_us();
    if (receive_us == 0) {
        /* 此块时间不可用，不能丢掉后再拼接后续字节，判本路不完整。 */
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_CLOCK, errno);
        video_abort();
        daq_event_context_clear(); return;
    }

    /* 只登记“收到视频字节”，不写日志。 */
    daq_health_note_receive(DAQ_HEALTH_FPV, receive_us);

    /* 视频采集仍然走原来的入队流程。 */
    push_chunk(buf, len, receive_us, seq);
    daq_event_context_clear();
}

/* 写线程 --------------------------------------------------------------------*/
static void *writer_thread(void *arg)
{
    (void) arg;

    while (1) {
        chunk_node *n = pop_chunk();
        if (!n) break;                 /* 收尾：队列已空且 stopped */

        pthread_mutex_lock(&g_q.mtx);
        int failed = g_q.failed;
        pthread_mutex_unlock(&g_q.mtx);
        daq_event_context("video_writer_chunk", n->seq, UINT64_MAX);
        if (!failed && !g_output_failed) {
            for (uint32_t i = 0; i < n->len && !g_output_failed; i++) {
                sps_observe_byte(n->data[i], n->ts, n->seq);
                process_byte(n->data[i], n->ts);
                g_input_offset++;
            }
        } else g_output_failed = 1;
        daq_event_context_clear();
        /* 故障后只释放剩余节点，不再向文件追加缺块后的字节。 */
        free(n->data);
        free(n);
    }

    daq_event_context("video_writer_final", UINT64_MAX, UINT64_MAX);
    if (!g_output_failed) sps_finish();
    if (!g_output_failed && g_frame_len > 0) {
        flush_frame();                 /* 最后一个不完整帧也落盘 */
    }
    daq_event_context_clear();
    return NULL;
}

/* 对外接口 ------------------------------------------------------------------*/
int liveview_capture_start(const char *out_dir)
{
    char path[256];
    T_DjiReturnCode rc;
    uint64_t watch_us;
    int thread_rc;
    if (!out_dir || !*out_dir || g_session_open) return -1;
    g_session_open = 1;
    snprintf(g_out_dir, sizeof(g_out_dir), "%s", out_dir);
    g_output_failed = 0;
    pthread_mutex_lock(&g_q.mtx);
    g_q.head = g_q.tail = NULL;
    g_q.queued_bytes = 0;
    g_q.failed = 0;
    g_q.stopped = 0;
    pthread_mutex_unlock(&g_q.mtx);
    g_frame_len = g_frame_has_vcl = g_frame_had_idr = 0;
    g_frame_offset = g_frame_seq = 0;
    g_callback_seq = g_input_offset = 0;
    memset(&g_sps, 0, sizeof(g_sps));
    daq_event_video_parameters(NULL);
    g_sc_n = g_need_hdr = 0;
    /* 主线程在启动writer/SDK之前分配初始内存，失败则立即走统一收尾。
     * 以后8MiB不足时，由writer按需扩容，不在SDK回调中realloc。 */
    if (frame_reserve(FRAME_INITIAL_BYTES) != 0) goto fail;

    snprintf(path, sizeof(path), "%s/video.h264", g_out_dir);
    g_fp_h264 = fopen(path, "wb");
    if (!g_fp_h264) { daq_event_error(DAQ_EVENT_FPV, DAQ_E_OPEN, errno); goto fail; }
    snprintf(path, sizeof(path), "%s/frames.csv", g_out_dir);
    g_fp_csv = fopen(path, "wb");
    if (!g_fp_csv) { daq_event_error(DAQ_EVENT_FPV, DAQ_E_OPEN, errno); goto fail; }
    static const char header[] = "frame_seq,first_time_us,byte_offset,byte_len,keyframe\n";
    if (daq_file_write(g_fp_csv, header, sizeof(header)-1, DAQ_EVENT_FPV, DAQ_E_HEADER) ||
        daq_file_flush(g_fp_csv, DAQ_EVENT_FPV)) goto fail;

    rc = DjiLiveview_Init();
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_INIT, rc); goto fail;
    }
    g_liveview_inited = 1;
    /* 先启动消费者，再开启SDK数据源；Start即刻触发回调时也有人处理队列。 */
    thread_rc = pthread_create(&g_writer, NULL, writer_thread, NULL);
    if (thread_rc) { daq_event_error(DAQ_EVENT_FPV, DAQ_E_THREAD_CREATE, thread_rc); goto fail; }
    g_writer_started = 1;
    watch_us = mono_us();
    if (!watch_us) { daq_event_error(DAQ_EVENT_FPV, DAQ_E_CLOCK, errno); goto fail; }
    daq_health_watch(DAQ_HEALTH_FPV, watch_us);
    g_stream_attempted = 1;
    rc = DjiLiveview_StartH264Stream(DAQ_LIVEVIEW_POSITION, DAQ_LIVEVIEW_SOURCE, h264_callback);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_FPV, DAQ_E_STREAM_START, rc); goto fail;
    }
    /* Start可能同步触发回调；期间发生分配/读钟/写入故障也不能返回启动成功。 */
    pthread_mutex_lock(&g_q.mtx);
    int failed = g_q.failed;
    pthread_mutex_unlock(&g_q.mtx);
    if (failed) goto fail;
    return 0;
fail:
    /* 启动失败和正常停止共用分阶段回收；不删除已生成的证据文件。 */
    liveview_capture_stop();
    return -1;
}

void liveview_capture_stop(void)
{
    daq_health_unwatch(DAQ_HEALTH_FPV);
    if (!g_session_open) return;
    /* 先关闭队列入口，再在锁外调用SDK，避免SDK等待回调、回调等待锁。 */
    pthread_mutex_lock(&g_q.mtx);
    g_q.stopped = 1;
    pthread_cond_broadcast(&g_q.cond);
    pthread_mutex_unlock(&g_q.mtx);
    if (g_stream_attempted) {
        T_DjiReturnCode rc = DjiLiveview_StopH264Stream(DAQ_LIVEVIEW_POSITION, DAQ_LIVEVIEW_SOURCE);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_FPV, DAQ_E_STREAM_STOP, rc);
        g_stream_attempted = 0;
    }
    if (g_liveview_inited) {
        T_DjiReturnCode rc = DjiLiveview_Deinit();
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_FPV, DAQ_E_DEINIT, rc);
        g_liveview_inited = 0;
    }
    if (g_writer_started) {
        int rc = pthread_join(g_writer, NULL);
        if (rc) {
            /* 不能证明writer已结束时，保留其可能使用的文件，禁止重启本模块。 */
            daq_event_error(DAQ_EVENT_FPV, DAQ_E_THREAD_JOIN, rc);
            return;
        }
        g_writer_started = 0;
    }
    daq_file_close(&g_fp_h264, DAQ_EVENT_FPV);
    daq_file_close(&g_fp_csv, DAQ_EVENT_FPV);
    /* join失败在上方已经return；只有确认writer不再访问缓存才能释放。 */
    frame_release();
    g_session_open = 0;
}

/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/
