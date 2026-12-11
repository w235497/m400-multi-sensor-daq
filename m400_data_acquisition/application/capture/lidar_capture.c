/**
 * @file    lidar_capture.c
 * @brief   L3 激光雷达实时点云采集实现。
 *
 * 数据流：
 *   飞机 L3 -> MOP 通道 49154(UNRELIABLE) -> DjiMopChannel_RecvData
 *      （接收线程，阻塞收包，天然串行）-> 打 CLOCK_MONOTONIC 到达时刻
 *      -> fwrite([mono8B][len4B][原始包] 进 pcsub_mission.bin)
 *
 * 与老项目差异（用户要求）：
 *   - 包头时间戳直接取点云包抵达妙算3 的 CLOCK_MONOTONIC 时刻，
 *     可直接用于多模态对齐，不再做传感器时钟 offset 标定；
 *   - 不再输出 pcsub_index.csv。
 */

#include <dji_camera_manager.h>
#include <dji_mop_channel.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "lidar_capture.h"
#include "capture_health.h"
#include "core/capture_events.h"
#include "core/capture_io.h"
#include <errno.h>
#include "core/config.h"

/* 编译期常量（运行时参数见 core/config.h，经 daq_config_get 读取） */
#define DAQ_LIDAR_RECV_BUF     (512u * 1024u) /* 官方 sample 同款收包缓冲 */
#define DAQ_LIDAR_INIT_WAIT_MS 1000          /* MOP init 重试等待 */

/* 收尾闸门 + 接收线程 ---------------------------------------------------------*/
static int g_stop = 0;
static int g_started = 0; /* 仅main访问，join后再回收线程资源 */
static int g_lidar_session_open, g_camera_inited, g_record_started;
static pthread_mutex_t g_stop_mtx = PTHREAD_MUTEX_INITIALIZER;

static int lidar_should_stop(void)
{
    int value;
    pthread_mutex_lock(&g_stop_mtx);
    value = g_stop;
    pthread_mutex_unlock(&g_stop_mtx);
    return value;
}
static void lidar_set_stop(int value)
{
    pthread_mutex_lock(&g_stop_mtx);
    g_stop = value;
    pthread_mutex_unlock(&g_stop_mtx);
}
static pthread_t g_rx;

/* 全局状态（g_ch 由接收线程置位、主线程在 join 后销毁，靠 join 建立 happens-before） */
static T_DjiMopChannelHandle g_ch = NULL;

/* 接收线程独占/主线程只读状态 ------------------------------------------------*/
static FILE *g_fp = NULL;
static char g_out_dir[128];
static uint64_t g_packet_count = 0;
static uint64_t g_byte_count = 0;

/* 时钟 ----------------------------------------------------------------------*/
static uint64_t mono_us(void)
{
    struct timespec ts;
    /* 读钟失败返回0，不能使用未取得的时间。 */
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (uint64_t) ts.tv_sec * 1000000ULL + (uint64_t) ts.tv_nsec / 1000ULL;
}

/* MOP 通道 init（M400 上 Core 启动后瞬时可能返回 0xD4，重试等待其就绪）--------*/
static T_DjiReturnCode mop_init_wait(void)
{
    const DaqConfig *cfg = daq_config_get();
    T_DjiReturnCode rc = DJI_ERROR_SYSTEM_MODULE_CODE_UNKNOWN;
    int attempt;

    for (attempt = 1; attempt <= cfg->lidar_init_retry; ++attempt) {
        rc = DjiMopChannel_Init();
        if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) return rc;
        daq_event_error(DAQ_EVENT_L3, DAQ_E_INIT, rc);
        struct timespec s = { DAQ_LIDAR_INIT_WAIT_MS / 1000,
                              (long)(DAQ_LIDAR_INIT_WAIT_MS % 1000) * 1000000L };
        nanosleep(&s, NULL);
    }
    return rc;
}

/* 接收线程：创建/连接通道 -> 阻塞收包 -> 打单调钟 -> 落盘 -----------------------*/
static void *rx_thread(void *arg)
{
    const DaqConfig *cfg = daq_config_get();
    E_DjiMountPosition pos = (E_DjiMountPosition)cfg->lidar_mount_pos;
    E_DjiChannelAddress addr = (E_DjiChannelAddress)((int)pos -
        (int)DJI_MOUNT_POSITION_PAYLOAD_PORT_NO1 + (int)DJI_CHANNEL_ADDRESS_PAYLOAD_PORT_NO1);
    uint16_t chId = (uint16_t)cfg->lidar_channel_id;
    T_DjiMopChannelHandle ch = NULL;
    T_DjiReturnCode rc;
    int connected = 0;
    int unexpected = 0;
    uint64_t recv_attempt_seq = 0, received_seq = 0;
    uint8_t *buf = malloc(DAQ_LIDAR_RECV_BUF);
    (void)arg;
    if (!buf) { daq_event_error(DAQ_EVENT_L3, DAQ_E_ALLOC, ENOMEM); unexpected = 1; goto done; }
    rc = DjiMopChannel_Create(&ch, DJI_MOP_CHANNEL_TRANS_UNRELIABLE);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_CREATE, rc); unexpected = 1; goto done;
    }
    /* 句柄只在本线程建立，main必须join成功后才能读取和销毁。 */
    g_ch = ch;
    for (int attempt = 1; attempt <= cfg->lidar_connect_retry && !lidar_should_stop(); ++attempt) {
        rc = DjiMopChannel_Connect(ch, addr, chId);
        if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) { connected = 1; break; }
        daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_CONNECT, rc);
        struct timespec wait = {cfg->lidar_connect_wait_ms / 1000,
            (long)(cfg->lidar_connect_wait_ms % 1000) * 1000000L};
        nanosleep(&wait, NULL);
    }
    if (!connected) { unexpected = !lidar_should_stop(); goto done; }

    while (!lidar_should_stop()) {
        uint32_t realLen = 0;
        /* 尝试序号每次调用递增。接收失败没有有效包，不能冒充雷达包序号。 */
        daq_event_context("mop_recv_attempt", recv_attempt_seq++, UINT64_MAX);
        rc = DjiMopChannel_RecvData(ch, buf, DAQ_LIDAR_RECV_BUF, &realLen);
        if (lidar_should_stop()) break;
        if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS && realLen > 0) {
            if (realLen > DAQ_LIDAR_RECV_BUF) {
                daq_event_error(DAQ_EVENT_L3, DAQ_E_LENGTH, realLen); unexpected = 1; break;
            }
            daq_event_context("lidar_received_payload", received_seq++, UINT64_MAX);
            /* R是RecvData返回后程序读取的本地单调钟，不是L3采样时间。 */
            uint64_t mono = mono_us();
            if (!mono) { daq_event_error(DAQ_EVENT_L3, DAQ_E_CLOCK, errno); unexpected = 1; break; }
            daq_health_note_receive(DAQ_HEALTH_LIDAR, mono);
            /* 保留原布局：[R 8B][len 4B][payload]。任一步短写后停止后续包，
             * 避免把后续包头拼进一个未完成包；已生成文件保留供排查。 */
            if (daq_file_write(g_fp, &mono, 8, DAQ_EVENT_L3, DAQ_E_LIDAR_WRITE) ||
                daq_file_write(g_fp, &realLen, 4, DAQ_EVENT_L3, DAQ_E_LIDAR_WRITE) ||
                daq_file_write(g_fp, buf, realLen, DAQ_EVENT_L3, DAQ_E_LIDAR_WRITE) ||
                daq_file_flush(g_fp, DAQ_EVENT_L3)) { unexpected = 1; break; }
            g_packet_count++;
            g_byte_count += realLen;
            continue;
        }
        if (rc == DJI_ERROR_MOP_CHANNEL_MODULE_CODE_CONNECTION_CLOSE) {
            daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_CLOSED, rc);
            struct timespec wait = {cfg->lidar_connect_wait_ms / 1000,
                (long)(cfg->lidar_connect_wait_ms % 1000) * 1000000L};
            nanosleep(&wait, NULL);
            if (lidar_should_stop()) break;
            rc = DjiMopChannel_Connect(ch, addr, chId);
            if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
                daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_RECONNECT, rc); unexpected = 1; break;
            }
            /* 通道连接成功不等于已有有效包；恢复由实际收包后的健康检查判断。 */
            continue;
        }
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
            daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_RECV, rc);
        struct timespec pause = {0, 20 * 1000 * 1000};
        nanosleep(&pause, NULL);
    }
done:
    free(buf);
    /* 线程异常终止不关闭监测，否则main会把失败一路误认为主动停止。 */
    if (unexpected && !lidar_should_stop()) daq_event_error(DAQ_EVENT_L3, DAQ_E_THREAD_EXIT, 0);
    daq_event_context_clear();
    return NULL;
}

/* 对外接口 ------------------------------------------------------------------*/
int lidar_capture_start(const char *out_dir)
{
    T_DjiReturnCode rc;
    char path[256];
    uint64_t watch_us;
    int thread_rc;
    if (!out_dir || !*out_dir || g_lidar_session_open) return -1;
    g_lidar_session_open = 1;
    snprintf(g_out_dir, sizeof(g_out_dir), "%s", out_dir);
    rc = DjiCameraManager_Init();
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_L3, DAQ_E_INIT, rc); goto fail;
    }
    g_camera_inited = 1;
    rc = DjiCameraManager_StartRecordPointCloud((E_DjiMountPosition)daq_config_get()->lidar_mount_pos);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        daq_event_error(DAQ_EVENT_L3, DAQ_E_RECORD_START, rc); goto fail;
    }
    g_record_started = 1;
    rc = mop_init_wait();
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) goto fail;
    snprintf(path, sizeof(path), "%s/pcsub_mission.bin", g_out_dir);
    g_fp = fopen(path, "wb");
    if (!g_fp) { daq_event_error(DAQ_EVENT_L3, DAQ_E_OPEN, errno); goto fail; }
    lidar_set_stop(0);
    g_packet_count = g_byte_count = 0;
    watch_us = mono_us();
    if (!watch_us) { daq_event_error(DAQ_EVENT_L3, DAQ_E_CLOCK, errno); goto fail; }
    daq_health_watch(DAQ_HEALTH_LIDAR, watch_us);
    thread_rc = pthread_create(&g_rx, NULL, rx_thread, NULL);
    if (thread_rc) { daq_event_error(DAQ_EVENT_L3, DAQ_E_THREAD_CREATE, thread_rc); goto fail; }
    g_started = 1;
    return 0;
fail:
    /* 只按已完成的阶段回收，不删除已有产物，错误码通过内存事件交给main。 */
    lidar_capture_stop();
    return -1;
}

void lidar_capture_stop(void)
{
    T_DjiReturnCode rc;
    daq_health_unwatch(DAQ_HEALTH_LIDAR);
    if (!g_lidar_session_open) return;
    lidar_set_stop(1);
    if (g_started) {
        /* 仍依赖SDK RecvData超时返回；不在另一线程并发销毁正在使用的句柄。 */
        int join_rc = pthread_join(g_rx, NULL);
        if (join_rc) { daq_event_error(DAQ_EVENT_L3, DAQ_E_THREAD_JOIN, join_rc); return; }
        g_started = 0;
    }
    if (g_ch) {
        rc = DjiMopChannel_Close(g_ch);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_CLOSE, rc);
        rc = DjiMopChannel_Destroy(g_ch);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_L3, DAQ_E_MOP_DESTROY, rc);
        g_ch = NULL;
    }
    if (g_record_started) {
        rc = DjiCameraManager_StopRecordPointCloud((E_DjiMountPosition)daq_config_get()->lidar_mount_pos);
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_L3, DAQ_E_RECORD_STOP, rc);
        g_record_started = 0;
    }
    if (g_camera_inited) {
        rc = DjiCameraManager_DeInit();
        if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) daq_event_error(DAQ_EVENT_L3, DAQ_E_DEINIT, rc);
        g_camera_inited = 0;
    }
    daq_file_close(&g_fp, DAQ_EVENT_L3);
    g_lidar_session_open = 0;
}

/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/
