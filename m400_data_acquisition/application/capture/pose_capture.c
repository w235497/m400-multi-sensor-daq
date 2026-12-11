/**
 * @file    pose_capture.c
 * @brief   位姿实时采集实现：DjiFcSubscription 订阅 -> 回调合成 -> 队列入队
 *           -> 写线程落盘 pose.bin。
 *
 * 数据流：
 *   POSITION_FUSED(50Hz)  -> position_callback  (回调线程，纯计算+入队，不写盘)
 *   QUATERNION(50Hz)      -> quaternion_callback(同上)
 *       合成 44 字节记录 -> 队列 -> writer_thread (唯一写盘者，显式小端 pack)
 *
 * 时间对齐：位姿时间戳来自飞控时基，靠 core/timebase 实测偏移换算到
 *   妙算3 CLOCK_MONOTONIC 单调钟（与 FPV 同源）。偏移待定期间缓冲前
 *   64 条，避免同一 pose.bin 混两种时基。
 *
 * 归属：采集层（capture/）。时间戳换算复用 core/timebase。
 */

#include <dji_fc_subscription.h>
#include <pthread.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "pose_capture.h"
#include "capture_health.h"
#include "core/capture_events.h"
#include "core/capture_io.h"
#include "core/capture_log.h"
#include <errno.h>
#include "core/timebase.h"
#include "core/config.h"

/* 弧度/角度换算 --------------------------------------------------------------*/
#define RAD_TO_DEG 57.29577951308232
#define HALF_PI    1.5707963267948966
#define PI         3.141592653589793

#define POSE_MAX_PENDING DAQ_TB_OFFSET_SAMPLES /* 缓冲容量 = 64 */

/* 位置异常只记录，不筛掉、不平滑、不替换位置，也不修改其时间戳。
 * 6m/s与3m容差是面向约3m/s测试场景的暂定告警规则，不是飞机速度限制。
 * 实际值从配置读取；距离门限 = 最大合理速度 * 实际时间间隔 + 固定容差。 */
/* 详细诊断现在直接进入core/capture_log的统一固定队列，不再等main搬运。 */

/* 队列节点 -------------------------------------------------------------------*/
typedef struct pose_node {
    DaqPoseRecord rec;
    struct pose_node *next;
} pose_node;

static struct {
    pose_node *head;
    pose_node *tail;
    pthread_mutex_t mtx;
    pthread_cond_t cond;
    int stopped;
    int failed;
    size_t count;
} g_q = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER,
    .stopped = 1
};

static int g_tearing_down = 0; /* 使用队列锁读取/设置回调闸门 */
static int g_pose_session_open, g_subscription_inited, g_position_subscribed, g_attitude_subscribed;

static int pose_is_stopping(void)
{
    int value;
    pthread_mutex_lock(&g_q.mtx);
    value = g_tearing_down;
    pthread_mutex_unlock(&g_q.mtx);
    return value;
}
static pthread_t g_writer;
static int g_writer_started = 0;
static FILE *g_fp_pose = NULL;

/* 时基 ----------------------------------------------------------------------*/
static DaqTimebase g_tb;

/* 装配状态（回调线程串行访问，与老项目一致；SDK 订阅回调在同一任务排队） */
static int      g_has_pos; /* 已缓存结构完整的位置；不代表数值正常或没有跳变 */
static double   g_lat_deg, g_lon_deg;
static float    g_alt_m;
static uint64_t g_pos_ts_us;
static uint16_t g_sat_count;

/* 恢复早期POS_VALID的粗略语义：数值/范围合法且可见卫星数>0。
 * 这不是精度保证。跳变告警不参与该标志判断，不改变保存的数据。 */
static int g_has_fix;

/* 每次保存“上一条结构完整且坐标可计算的位置”，只用于相邻点诊断。
 * 即使上一条已经触发跳变，也照样作为下一条的比较基准：不暗中挑选正常点。
 * 因此跳出去再回来可能产生两条告警，这是保留观测而非自动纠错。 */
typedef struct//新增一个结构，记住上一条的位置
{
    uint64_t air_us;//保存这条位置对应的飞控时间，单位微妙
    double lat_deg, lon_deg;//保存纬度、经度
    float alt_m;//保存高度米
} PositionObservation;

//保存真正比较状态的变量
static PositionObservation g_previous_position;//保存上一条可以用来计算位置距离的位置
static int g_have_previous_position;//表示当前有没有上一条位置

/* 诊断与pose.bin分开保存；回调只提交内存日志队列，日志线程才写文件。 */
typedef struct//异常说明
{
    int reason; /* 1坐标异常，2时间未递增，3距离跳变 */
    int has_previous;//本次异常有没有上一条的位置
    PositionObservation previous, current;//前后两个位置各自飞控时间
    uint64_t dt_us;//两条位置相差多少微妙。
    double distance_m, limit_m, speed_mps, max_speed_mps, tolerance_m;
    //distance_m:两个位置直接的近似三维距离.    limit_m:本次判断实际使用的距离门限
    //speed_mps:用距离除以时间间隔得到的推算速度。  max_speed_mps:配置中的速度参数
    //tolerance_m:配置中的距离容差，转为了米。
    uint16_t visible_satellites;//当前位置的可见卫星星数
} PositionDiagnostic;

static int      g_has_att;
static float    g_pitch_deg, g_roll_deg, g_yaw_deg;
static uint64_t g_att_ts_us;

static unsigned long g_pend_n;
static DaqPoseRecord g_pend[POSE_MAX_PENDING];

/* 统计 ----------------------------------------------------------------------*/
static unsigned long g_pos_events;
static unsigned long g_att_events;
static unsigned long g_emitted;
static unsigned long g_rejected_missing;   /* 尺寸不符 */
static unsigned long g_emitted_att_stale;  /* 发出的记录里姿态已过期 */
static unsigned long g_emitted_no_fix;     /* 发出的记录未设置粗略位置有效标志 */
static unsigned long g_emitted_synced;     /* 已换算到单调钟的条数 */


//
/* 时钟 ----------------------------------------------------------------------*/
static uint64_t mono_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t) ts.tv_sec * 1000000ULL + (uint64_t) ts.tv_nsec / 1000ULL;
}

/* =====================================================================
 * 显式小端序列化（不 memcpy 结构体，避免 padding 垃圾与字节序依赖）
 * ===================================================================== */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t) (v & 0xFFu);
    p[1] = (uint8_t) ((v >> 8) & 0xFFu);
}
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t) (v & 0xFFu);
    p[1] = (uint8_t) ((v >> 8) & 0xFFu);
    p[2] = (uint8_t) ((v >> 16) & 0xFFu);
    p[3] = (uint8_t) ((v >> 24) & 0xFFu);
}
static void put_u64(uint8_t *p, uint64_t v)
{
    int i;
    for (i = 0; i < 8; ++i) p[i] = (uint8_t) ((v >> (8 * i)) & 0xFFu);
}
static void put_f32(uint8_t *p, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    put_u32(p, bits);
}
static void put_f64(uint8_t *p, double v)
{
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    put_u64(p, bits);
}

/* 位姿记录 pack：44 字节小端
 * offset 0  8 timestamp_us
 *        8  8 lat_deg
 *       16  8 lon_deg
 *       24  4 alt_m
 *       28  4 pitch_deg
 *       32  4 roll_deg
 *       36  4 yaw_deg
 *       40  4 flags                                     */
static void pack_pose(uint8_t out[DAQ_POSE_RECORD_SIZE], const DaqPoseRecord *r)
{
    put_u64(out + 0, r->timestamp_us);
    put_f64(out + 8, r->lat_deg);
    put_f64(out + 16, r->lon_deg);
    put_f32(out + 24, r->alt_m);
    put_f32(out + 28, r->pitch_deg);
    put_f32(out + 32, r->roll_deg);
    put_f32(out + 36, r->yaw_deg);
    put_u32(out + 40, r->flags);
}

/* 64 字节文件头（与老项目 storage.c 布局一致） */
static void build_file_header(uint8_t out[DAQ_FILE_HEADER_SIZE])
{
    memset(out, 0, DAQ_FILE_HEADER_SIZE);
    out[0] = 'D';
    out[1] = 'Q';
    out[2] = 'S';
    out[3] = 'D';
    put_u16(out + 4, 2u);                                    /* format_version */
    put_u16(out + 6, (uint16_t) DAQ_FILE_TYPE_POSE);
    put_u32(out + 8, DAQ_POSE_RECORD_SIZE);
    put_u32(out + 12, DAQ_FILE_HEADER_SIZE);
    out[16] = (uint8_t) DAQ_TIME_DOMAIN_PAYLOAD_LOCAL;       /* 妙算3单调钟 */
    out[17] = 1u;                                            /* little-endian */
    put_u16(out + 18, (uint16_t) (DAQ_UNIT_LATLON_DEGREE |
                                  DAQ_UNIT_ATTITUDE_DEGREE |
                                  DAQ_UNIT_ALT_METER));
    put_u32(out + 20, 0u);
    put_u64(out + 24, 0u);                                   /* created_unix_ms */
    put_u64(out + 32, 0u);                                   /* session_id */
}

/* =====================================================================
 * 四元数 -> ZYX 欧拉角（度）
 * ===================================================================== */
static void quaternion_to_euler_deg(float q0, float q1, float q2, float q3,
                                    float *yaw_deg, float *pitch_deg, float *roll_deg)
{
    double w = q0, x = q1, y = q2, z = q3;
    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    double sinp = 2.0 * (w * y - z * x);
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    double pitch;

    if (sinp >= 1.0) pitch = HALF_PI;
    else if (sinp <= -1.0) pitch = -HALF_PI;
    else pitch = asin(sinp);

    if (roll_deg)  *roll_deg  = (float) (atan2(sinr_cosp, cosr_cosp) * RAD_TO_DEG);
    if (pitch_deg) *pitch_deg = (float) (pitch * RAD_TO_DEG);
    if (yaw_deg)   *yaw_deg   = (float) (atan2(siny_cosp, cosy_cosp) * RAD_TO_DEG);
}

/* =====================================================================
 * 队列操作
 * ===================================================================== */
static int push_pose(const DaqPoseRecord *r)
{
    pose_node *n = malloc(sizeof(*n));
    if (!n) { daq_event_error(DAQ_EVENT_POSE, DAQ_E_ALLOC, ENOMEM); return -1; }
    n->rec = *r;
    n->next = NULL;
    pthread_mutex_lock(&g_q.mtx);
    if (g_q.stopped || g_q.failed) {
        pthread_mutex_unlock(&g_q.mtx); free(n); return -1;
    }
    /* 8192条积压约164秒的50Hz记录，限额防止磁盘阻塞耗尽进程内存。
     * 超限拒绝本条并记次数，不把丢失记录算成成功发出。 */
    if (g_q.count >= 8192u) {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_QUEUE_LIMIT, g_q.count);
        pthread_mutex_unlock(&g_q.mtx); free(n); return -1;
    }
    if (g_q.tail) g_q.tail->next = n;
    else g_q.head = n;
    g_q.tail = n;
    g_q.count++;
    pthread_cond_signal(&g_q.cond);
    pthread_mutex_unlock(&g_q.mtx);
    return 0;
}

static pose_node *pop_pose(void)
{
    pthread_mutex_lock(&g_q.mtx);
    while (!g_q.head && !g_q.stopped) {
        pthread_cond_wait(&g_q.cond, &g_q.mtx);
    }
    pose_node *n = g_q.head;
    if (n) {
        g_q.head = n->next;
        if (!g_q.head) g_q.tail = NULL;
        g_q.count--;
    }
    pthread_mutex_unlock(&g_q.mtx);
    return n;
}

/* =====================================================================
 * 合成与落盘
 * ===================================================================== */
static void flush_pending(void);

/* 位置到达 -> 尝试合成记录并发出 */
static void try_emit(void)
{
    DaqPoseRecord rec;
    uint64_t ts_us;
    int synced = 0;
    if (!g_has_pos) { g_rejected_missing++; return; }

    memset(&rec, 0, sizeof(rec));

    ts_us = g_pos_ts_us;
    if (daq_timebase_air_to_local(&g_tb, g_pos_ts_us, &ts_us) == 0) {
        synced = 1;
        g_emitted_synced++;
    }

    rec.timestamp_us = ts_us;
    rec.lat_deg = g_lat_deg;
    rec.lon_deg = g_lon_deg;
    rec.alt_m = g_alt_m;
    rec.pitch_deg = 0.0f;
    rec.roll_deg = 0.0f;
    rec.yaw_deg = 0.0f;

    if (g_has_fix) {
        rec.flags = DAQ_POSE_FLAG_POS_VALID;
    } else {
        g_emitted_no_fix++;
    }

    if (g_has_att) {
        uint64_t age = (g_pos_ts_us >= g_att_ts_us) ? (g_pos_ts_us - g_att_ts_us) : 0;
        if (age <= (uint64_t) daq_config_get()->pose_attitude_fresh_us) {
            rec.pitch_deg = g_pitch_deg;
            rec.roll_deg = g_roll_deg;
            rec.yaw_deg = g_yaw_deg;
            rec.flags |= DAQ_POSE_FLAG_ATT_VALID;
        } else {
            g_emitted_att_stale++;
        }
    }

    daq_event_condition(DAQ_EVENT_POSE, DAQ_E_ATT_STALE,
                         !(rec.flags & DAQ_POSE_FLAG_ATT_VALID),
                         g_has_att && g_pos_ts_us >= g_att_ts_us ? g_pos_ts_us - g_att_ts_us : 0);
    /* 64个观测尚未收齐属于等待，不是标定失败。已拒绝或换算失败才置异常。 */
    daq_event_condition(DAQ_EVENT_POSE, DAQ_E_TIME_SYNC,
                         !synced && !daq_timebase_air_offset_pending(&g_tb),
                         g_tb.air_local_jitter_us);

    if (synced) {
        rec.flags |= DAQ_POSE_FLAG_TIME_SYNCED;
    }

    if (!synced) {
        if (daq_timebase_air_offset_pending(&g_tb) &&
            g_pend_n < POSE_MAX_PENDING) {
            g_pend[g_pend_n++] = rec;
            return;
        }
    } else {
        flush_pending();
    }

    if (push_pose(&rec) == 0) g_emitted++;
}

/* 把「偏移待定期间攒下的记录」换算后写出去（偏移刚定下来那一刻生效） */
static void flush_pending(void)
{
    unsigned long i;
    if (g_pend_n == 0) return;
    for (i = 0; i < g_pend_n; ++i) {
        uint64_t local_us;
        if (daq_timebase_air_to_local(&g_tb, g_pend[i].timestamp_us, &local_us) == 0) {
            g_pend[i].timestamp_us = local_us;
            g_pend[i].flags |= DAQ_POSE_FLAG_TIME_SYNCED;
            g_emitted_synced++;
        }
        if (push_pose(&g_pend[i]) == 0) g_emitted++;
    }
    g_pend_n = 0;
}

/* 收尾：尽力提交剩余缓冲；不能换算则保留原时域。分配或写入失败仍需查异常日志。 */
static void finish_pending(void)
{
    flush_pending();
}


/* 发现一次位置异常就提交一次，不再经过“main每秒搬运”的第二层队列。
 * 有界格式化会消耗少量CPU，但不申请堆内存、不写磁盘；满时由日志层统计遗漏。
 * source_position_seq是完整位置消息计数，不是pose.bin成功写出的记录索引。 */
static void remember_position_diagnostic(const PositionDiagnostic *d)
{
    const char *event = d->reason == 1 ? "POSITION_VALUE_INVALID" :
                        d->reason == 2 ? "POSITION_TIME_NONINCREASING" : "POSITION_JUMP";
    daq_log_write(DAQ_LOG_WARNING, "POSE", event,
        "source_position_seq=%lu air_time_domain=flight_controller has_previous=%d "
        "prev_air_us=%llu prev_lat_deg=%.17g prev_lon_deg=%.17g prev_alt_m=%.9g "
        "air_us=%llu lat_deg=%.17g lon_deg=%.17g alt_m=%.9g "
        "dt_us=%llu distance_m=%.6f speed_mps=%.6f limit_m=%.6f "
        "max_speed_mps=%.3f tolerance_m=%.3f visible_satellites=%u "
        "motion_computed=%d action=record_only",
        g_pos_events, d->has_previous, (unsigned long long)d->previous.air_us,
        d->previous.lat_deg, d->previous.lon_deg, (double)d->previous.alt_m,
        (unsigned long long)d->current.air_us, d->current.lat_deg, d->current.lon_deg,
        (double)d->current.alt_m, (unsigned long long)d->dt_us,
        d->distance_m, d->speed_mps, d->limit_m, d->max_speed_mps, d->tolerance_m,
        (unsigned)d->visible_satellites, d->reason == 3);
}

/* SDK给的是经纬度，这里先计算球面水平距离，再合入高度差。
 * haversine能跨越±180度经线，避免直接把经纬度差当米。
 * 地球半径近似仅用于粗略跳变告警，不用于导航、测绘或坐标修正。 */
static double position_distance_m(const PositionObservation *a,
                                  const PositionObservation *b)
{
    const double deg_to_rad = 1.0 / RAD_TO_DEG;
    double lat1 = a->lat_deg * deg_to_rad;
    double lat2 = b->lat_deg * deg_to_rad;
    double dlat = lat2 - lat1;
    double dlon = (b->lon_deg - a->lon_deg) * deg_to_rad;
    double h = sin(dlat / 2) * sin(dlat / 2) +
               cos(lat1) * cos(lat2) * sin(dlon / 2) * sin(dlon / 2);
    if (h < 0) h = 0;
    if (h > 1) h = 1; /* 浮点舍入不能使sqrt/asin越界 */
    return hypot(6371008.8 * 2 * asin(sqrt(h)), (double)b->alt_m - a->alt_m);
}

/* 每条结构完整的位置都经过这里，但本函数不决定它能否保存。
 * 坐标异常：记录原数值、断开比较链；下一条可计算位置只建立新基准。
 * 时间倒退/重复：记录异常，不做无符号下溢或除零；以本条建立新基准。
 * 普通相邻点：使用飞控原始时间差，避免把位置采样间隔混成回调到达间隔。
 * 有漏包时用实际dt，不假定每条恰好20ms，也不做插值。 */
static void monitor_position(const PositionObservation *current, int coordinates_ok,
                              uint16_t satellites)
{
    PositionDiagnostic d;
    const DaqConfig *cfg = daq_config_get();
    memset(&d, 0, sizeof(d));
    d.current = *current;
    d.has_previous = g_have_previous_position;
    d.previous = g_previous_position;
    d.visible_satellites = satellites;
    d.max_speed_mps = cfg->pose_jump_max_speed_mps;
    d.tolerance_m = cfg->pose_jump_tolerance_mm / 1000.0;
    if (!coordinates_ok) {
        d.reason = 1;
        remember_position_diagnostic(&d);
        g_have_previous_position = 0;
        return;
    }
    if (g_have_previous_position) {
        if (current->air_us <= g_previous_position.air_us) {
            d.reason = 2;
        } else {
            d.dt_us = current->air_us - g_previous_position.air_us;
            d.distance_m = position_distance_m(&g_previous_position, current);
            d.speed_mps = d.distance_m / ((double)d.dt_us / 1000000.0);
            d.limit_m = d.max_speed_mps * ((double)d.dt_us / 1000000.0) + d.tolerance_m;
            if (d.distance_m > d.limit_m) d.reason = 3;
        }
        if (d.reason) remember_position_diagnostic(&d);
    }
    /* 无论是否跳变都更新，绝不拿“修正后的点”覆盖原始位置。 */
    g_previous_position = *current;
    g_have_previous_position = 1;
}

/* =====================================================================
 * SDK 订阅回调（回调线程，纯计算+入队，绝不写盘）
 * ===================================================================== */
static T_DjiReturnCode position_callback(const uint8_t *data, uint16_t data_size,
                                         const T_DjiDataTimestamp *timestamp)
{
    T_DjiFcSubscriptionPositionFused pf;
    uint64_t air_us, local_us;

    if (pose_is_stopping()) return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    daq_event_context("pose_callback", UINT64_MAX, UINT64_MAX);
    if (!data || !timestamp)//消息或时间戳缺失，无法安全读取
    {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_LENGTH, data_size);
        g_has_pos = 0;
        g_has_fix = 0;
        daq_event_context_clear();
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }

    /* 记录一次「飞机时基 vs 到达时刻」用于偏移估计 */
    air_us = daq_timebase_compose(timestamp->millisecond, timestamp->microsecond);
    daq_event_context("position_callback", g_pos_events + 1, air_us);
    local_us = mono_us();//读取本机单调钟；air_us才是上方组合的飞控时间
    if (local_us == 0)
    {
        daq_event_condition(DAQ_EVENT_POSE, DAQ_E_CLOCK_QUALITY, 1, errno);
        /* 无本地观测不能参与偏移估计，但仍保留位置及其原始飞控时间。 */
    } else {
        daq_event_condition(DAQ_EVENT_POSE, DAQ_E_CLOCK_QUALITY, 0, 0);
        daq_timebase_note_air_to_local(&g_tb, air_us, local_us);
    }

    /* 真机 data_size=24 而 pack(1) 的 sizeof 为 22，判据放宽为「不小于」 */
    if (data_size < sizeof(T_DjiFcSubscriptionPositionFused)) {
        g_rejected_missing++;
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_LENGTH, data_size);
        g_has_pos = 0;
        g_has_fix = 0;
        daq_event_context_clear();
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }

    /* 收到了结构完整的位置消息。
    * 这里只登记接收，后面的跳变诊断独立执行且不拦截位置。 */
    if (local_us) daq_health_note_receive(DAQ_HEALTH_POSITION, local_us);
    memcpy(&pf, data, sizeof(pf));

    /* 只判定数值能否计算距离，不因数值异常或跳变而return。
     * 完整原消息按既有单位约定保存：经纬度rad转degree，高度保持SDK原值。
     * NaN/Inf/越界坐标也保留，另写异常日志；不把异常坐标改成0。 */
    int coordinates_ok = isfinite(pf.latitude) && isfinite(pf.longitude) &&
                         isfinite(pf.altitude) &&
                         pf.latitude >= -HALF_PI && pf.latitude <= HALF_PI &&
                         pf.longitude >= -PI && pf.longitude <= PI;
    g_pos_events++;
    g_lat_deg = pf.latitude * RAD_TO_DEG;
    g_lon_deg = pf.longitude * RAD_TO_DEG;
    g_alt_m = pf.altitude;
    g_sat_count = pf.visibleSatelliteNumber;
    g_pos_ts_us = air_us;
    g_has_pos = 1;
    /* 不再依赖GPS_DETAILS的1Hz质量门限。该标志仅作粗略说明，绝不挡住入队。
     * 跳变不会修改POS_VALID；它是否异常由日志单独表达。 */
    g_has_fix = coordinates_ok && g_sat_count > 0;
    PositionObservation current = { air_us, g_lat_deg, g_lon_deg, g_alt_m };
    monitor_position(&current, coordinates_ok, g_sat_count);

    try_emit();
    daq_event_context_clear();
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode quaternion_callback(const uint8_t *data, uint16_t data_size,
                                           const T_DjiDataTimestamp *timestamp)
{
    T_DjiFcSubscriptionQuaternion q;
    uint64_t receive_us;

    if (pose_is_stopping()) return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    daq_event_context("pose_callback", UINT64_MAX, UINT64_MAX);
    if (!data || !timestamp) {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_LENGTH, data_size);
        daq_event_context_clear(); return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    daq_event_context("quaternion_callback", g_att_events + 1,
        daq_timebase_compose(timestamp->millisecond, timestamp->microsecond));
    if (data_size < sizeof(T_DjiFcSubscriptionQuaternion)) {
        g_rejected_missing++;
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_LENGTH, data_size);
        daq_event_context_clear();
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }

    /* 本地时间只用于接收健康监测，不改变原有飞控姿态时间。 */
    receive_us = mono_us();
    if (receive_us != 0) {
        daq_health_note_receive(DAQ_HEALTH_ATTITUDE, receive_us);
    }
    memcpy(&q, data, sizeof(q));
    /* 非有限四元数不能生成可信欧拉角，清除缓存可用性并记录质量条件。 */
    if (!isfinite(q.q0) || !isfinite(q.q1) || !isfinite(q.q2) || !isfinite(q.q3)) {
        g_has_att = 0;
        daq_event_condition(DAQ_EVENT_POSE, DAQ_E_ATTITUDE_VALUE, 1, 0);
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_ATTITUDE_VALUE, 0);
        daq_event_context_clear();
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    daq_event_condition(DAQ_EVENT_POSE, DAQ_E_ATTITUDE_VALUE, 0, 0);
    g_att_events++;
    quaternion_to_euler_deg(q.q0, q.q1, q.q2, q.q3,
                            &g_yaw_deg, &g_pitch_deg, &g_roll_deg);
    g_att_ts_us = daq_timebase_compose(timestamp->millisecond, timestamp->microsecond);
    g_has_att = 1;
    /* 姿态不单独产出记录：一条位姿 = 位置 + 缓存姿态；没有新增插值。 */
    daq_event_context_clear();
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

/* =====================================================================
 * 写线程（唯一写盘者）
 * ===================================================================== */
static void *writer_thread(void *arg)
{
    (void)arg;
    uint8_t buf[DAQ_POSE_RECORD_SIZE];
    int io_failed = 0;
    uint64_t record_seq = 0; /* 接受队列的记录顺序，不是收到消息的顺序。 */
    while (1) {
        pose_node *n = pop_pose();
        if (!n) break;
        daq_event_context("pose_writer_record", record_seq++, UINT64_MAX);
        if (!io_failed) {
            pack_pose(buf, &n->rec);
            if (daq_file_write(g_fp_pose, buf, sizeof(buf), DAQ_EVENT_POSE, DAQ_E_POSE_WRITE) ||
                daq_file_flush(g_fp_pose, DAQ_EVENT_POSE)) {
                /* 一条44字节记录短写后停止后续写入，避免解析器跨错位边界读取。
                 * 通知生产者停止入队；现有节点仍逐个释放，不泄漏。 */
                io_failed = 1;
                pthread_mutex_lock(&g_q.mtx);
                g_q.failed = 1;
                pthread_mutex_unlock(&g_q.mtx);
            }
        }
        daq_event_context_clear();
        free(n);
    }
    return NULL;
}

/* =====================================================================
 * 对外接口
 * ===================================================================== */
int pose_capture_start(const char *out_dir)
{
    char path[512];
    uint8_t hdr[DAQ_FILE_HEADER_SIZE];
    T_DjiReturnCode rc;
    uint64_t watch_us;
    int thread_rc;
    if (!out_dir || !*out_dir || g_pose_session_open) return -1;
    g_pose_session_open = 1;
    daq_timebase_init(&g_tb);

    /* 启动新架次清空比较基准；上次生产者必须已经退出。 */
    memset(&g_previous_position, 0, sizeof(g_previous_position));
    g_have_previous_position = 0;
    g_has_pos = g_has_fix = g_has_att = 0;
    g_lat_deg = g_lon_deg = 0.0;
    g_alt_m = 0.0f;
    g_pitch_deg = g_roll_deg = g_yaw_deg = 0.0f;
    g_pos_ts_us = g_att_ts_us = 0;
    g_sat_count = 0;
    g_pend_n = 0;
    g_pos_events = g_att_events = g_emitted = 0;
    g_rejected_missing = 0;
    g_emitted_att_stale = g_emitted_no_fix = g_emitted_synced = 0;

    snprintf(path, sizeof(path), "%s/pose.bin", out_dir);
    g_fp_pose = fopen(path, "wb");
    if (!g_fp_pose) { daq_event_error(DAQ_EVENT_POSE, DAQ_E_OPEN, errno); goto fail; }
    build_file_header(hdr);
    if (daq_file_write(g_fp_pose, hdr, sizeof(hdr), DAQ_EVENT_POSE, DAQ_E_HEADER) ||
        daq_file_flush(g_fp_pose, DAQ_EVENT_POSE)) goto fail;
    pthread_mutex_lock(&g_q.mtx);
    g_q.head = g_q.tail = NULL;
    g_q.count = 0;
    g_q.stopped = g_q.failed = g_tearing_down = 0;
    pthread_mutex_unlock(&g_q.mtx);
    rc = DjiFcSubscription_Init();
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_INIT, rc); goto fail;
    }
    g_subscription_inited = 1;
    /* 写线程先就绪，订阅接口即刻回调时也能消费队列。 */
    thread_rc = pthread_create(&g_writer, NULL, writer_thread, NULL);
    if (thread_rc) { daq_event_error(DAQ_EVENT_POSE, DAQ_E_THREAD_CREATE, thread_rc); goto fail; }
    g_writer_started = 1;
    watch_us = mono_us();
    if (!watch_us) { daq_event_error(DAQ_EVENT_POSE, DAQ_E_CLOCK, errno); goto fail; }
    daq_health_watch(DAQ_HEALTH_POSITION, watch_us);
    daq_health_watch(DAQ_HEALTH_ATTITUDE, watch_us);
    rc = DjiFcSubscription_SubscribeTopic(DJI_FC_SUBSCRIPTION_TOPIC_POSITION_FUSED,
                                          DJI_DATA_SUBSCRIPTION_TOPIC_50_HZ, position_callback);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_SUB_POSITION, rc); goto fail;
    }
    g_position_subscribed = 1;
    rc = DjiFcSubscription_SubscribeTopic(DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION,
                                          DJI_DATA_SUBSCRIPTION_TOPIC_50_HZ, quaternion_callback);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_POSE, DAQ_E_SUB_ATTITUDE, rc); goto fail;
    }
    g_attitude_subscribed = 1;
    return 0;
fail:
    pose_capture_stop();
    return -1;
}

void pose_capture_stop(void)
{
    T_DjiReturnCode rc;
    daq_health_unwatch(DAQ_HEALTH_POSITION);
    daq_health_unwatch(DAQ_HEALTH_ATTITUDE);
    if (!g_pose_session_open) return;
    pthread_mutex_lock(&g_q.mtx);
    g_tearing_down = 1;
    pthread_mutex_unlock(&g_q.mtx);
    /* 保留现有FIFO退订与500ms排空策略；只处理本次真正订阅成功的主题。 */
    if (g_position_subscribed) {
        rc = DjiFcSubscription_UnSubscribeTopic(DJI_FC_SUBSCRIPTION_TOPIC_POSITION_FUSED);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_POSE, DAQ_E_UNSUBSCRIBE, rc);
        struct timespec drain = {0, 500 * 1000 * 1000};
        nanosleep(&drain, NULL);
        g_position_subscribed = 0;
    }
    if (g_attitude_subscribed) {
        rc = DjiFcSubscription_UnSubscribeTopic(DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_POSE, DAQ_E_UNSUBSCRIBE, rc);
        g_attitude_subscribed = 0;
    }
    if (g_subscription_inited) {
        rc = DjiFcSubscription_DeInit();
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_POSE, DAQ_E_DEINIT, rc);
        g_subscription_inited = 0;
    }
    if (g_writer_started) {
        /* 即使会话不足2秒也必须交代未同步记录：等待未完成与标定被拒绝分开。
         * detail分别是已收集的样本数或偏移极差(us)，不改变原有记录时域。 */
        if (g_tb.air_local_n && !daq_timebase_air_sync_ok(&g_tb)) {
            if (daq_timebase_air_offset_pending(&g_tb))
                daq_event_error(DAQ_EVENT_POSE, DAQ_E_TIME_INCOMPLETE, g_tb.air_local_n);
            else daq_event_error(DAQ_EVENT_POSE, DAQ_E_TIME_REJECTED, g_tb.air_local_jitter_us);
        }
        /* 只有writer存在时才入队冲刷待定记录；写入失败时push会拒绝，不假计成功。 */
        finish_pending();
        pthread_mutex_lock(&g_q.mtx);
        g_q.stopped = 1;
        pthread_cond_broadcast(&g_q.cond);
        pthread_mutex_unlock(&g_q.mtx);
        int join_rc = pthread_join(g_writer, NULL);
        if (join_rc) { daq_event_error(DAQ_EVENT_POSE, DAQ_E_THREAD_JOIN, join_rc); return; }
        g_writer_started = 0;
    }
    daq_file_close(&g_fp_pose, DAQ_EVENT_POSE);
    g_pose_session_open = 0;
}

/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/
