/**
 * @file    main.c
 * @brief   多模态数据采集程序：PSDK 连接飞机后启动 FPV 视频 + 位姿 + L3 激光
 *          雷达点云采集，主线程阻塞等待退出信号，采集在后台线程进行，
 *          收到 SIGTERM/SIGINT 后收尾落盘。
 *
 * 复用官方 sample_c 的 common/osal 与 manifold3/hal，保留核心链路：
 *   PrepareSystemEnvironment -> FillInUserInfo -> DjiCore_Init
 *   -> DjiCore_SetAlias -> DjiCore_ApplicationStart -> 启动采集 -> 主循环等待退出
 */

/* Includes ------------------------------------------------------------------*/
#include "widget/daq_widget.h"
#include <dji_platform.h>
#include <dji_logger.h>
#include <dji_core.h>
#include <utils/util_misc.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <time.h>
#include <sys/stat.h>
#include<errno.h>
#include "osal/osal.h"
#include "hal_usb_bulk.h"
#include "dji_sdk_app_info.h"
#include "capture/liveview_capture.h"
#include "capture/pose_capture.h"
#include "capture/lidar_capture.h"
#include "capture/capture_health.h"
#include "core/capture_log.h"
#include "core/capture_events.h"
#include "core/config.h"

/* Private functions declaration ---------------------------------------------*/
static T_DjiReturnCode DjiUser_PrepareSystemEnvironment(void);
static T_DjiReturnCode DjiUser_FillInUserInfo(T_DjiUserInfo *userInfo);
static T_DjiReturnCode DjiUser_PrintConsole(const uint8_t *data, uint16_t dataLen);
static void DjiUser_NormalExitHandler(int signalNum);
static int make_sortie_dir(char *out, size_t out_len);
static void daq_request_start(void);
static void daq_request_stop(void);
static int daq_capture_start(void);
static void daq_capture_stop(void);

/* 主线程周期检查接收状态，只在异常发生或恢复时输出。 */
static void daq_check_capture_health(void);

/* 退出标志：signal 置 0 令主循环收尾（flush 视频数据后退出） */
static volatile sig_atomic_t g_running = 0;
static char g_sortie_dir[128];
static volatile int g_captureRunning = 0; /* 采集实际状态：1=运行中 */
static volatile int g_reqRun = 0;         /* 遥控器开关期望状态：1=运行 */
static volatile int g_lastReq = 0;        /* 上一次已执行的期望状态，用于边沿触发 */

/* 只由主线程使用，不需要与采集回调共享。
 * 0：当前没有超时告警；1：已经告警，持续异常时不重复输出。 */
static int g_health_warned[DAQ_HEALTH_COUNT];

/* 避免检查函数读钟失败时，每轮重复输出同一错误。 */
static int g_health_clock_failed = 0;

/* Exported functions definition ---------------------------------------------*/
int main(int argc, char **argv)
{
    T_DjiReturnCode returnCode;
    T_DjiUserInfo userInfo;

    USER_UTIL_UNUSED(argc); //告诉编译器不要报错argc未使用
    USER_UTIL_UNUSED(argv); //告诉编译器不要报错argv未使用

    signal(SIGTERM, DjiUser_NormalExitHandler);  //注册退出信号
    signal(SIGINT, DjiUser_NormalExitHandler);

    /* Step 1: 注册 osal / 日志 / USB bulk 等平台处理器 */
    returnCode = DjiUser_PrepareSystemEnvironment();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("Prepare system environment error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    /* Step 2: 填入 dji_sdk_app_info.h 中的 App 信息 */
    returnCode = DjiUser_FillInUserInfo(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("Fill user info error, please check dji_sdk_app_info.h");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    /* Step 3: 初始化 Payload SDK 核心 */
    returnCode = DjiCore_Init(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("Core init error");
        sleep(1);
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    returnCode = DjiCore_SetAlias("M400_DATA_ACQUISITION");
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("Set alias error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    /* Step 4: 初始化遥控器自定义控件（开关 + 浮窗状态显示）。
     *         须在 DjiCore_Init 之后、DjiCore_ApplicationStart 之前调用。
     *         widget_file 目录可用环境变量 DAQ_WIDGET_DIR 指定，默认 ./widget_file。 */
    {
        const char *widget_dir = getenv("DAQ_WIDGET_DIR");
        if (!widget_dir || !*widget_dir)
            widget_dir = "./widget_file";
        if (daq_widget_init(widget_dir, daq_request_start, daq_request_stop) != 0)
        {
            USER_LOG_WARN("widget init failed (dir=%s), remote-control switch unavailable", widget_dir);
        }
    }

    /* Step 5: 启动应用（完成与飞机的握手） */
    returnCode = DjiCore_ApplicationStart();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("Start sdk application error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    /* Step 6: 加载运行时配置（缺失回退内置默认值）。采集不与进程启动绑定：
     *         上电后处于“已停止”状态，由飞手在遥控器上拨动开关来开始 / 终止采集。 */
    {
        const char *cfg_path = getenv("DAQ_CONFIG");
        //如果环境变量为空或者不存在，使用默认路径
        if (!cfg_path || !*cfg_path)
            cfg_path = "../daq_config.conf";
        if (daq_config_load(cfg_path) != 0)
        {
            USER_LOG_WARN("config '%s' not found, use built-in defaults", cfg_path);
        }
    }

    /* 主循环：阻塞等待退出信号。采集在后台线程进行，主线程本身不处理数据，
     * 但必须保持存活——若 main 在此返回，进程退出，后台采集线程随之终止。
     * g_running 由 SIGTERM/SIGINT 处理函数置 0，触发下方收尾。
     * 主线程同时负责响应遥控器开关：仅在期望状态发生变化时才执行一次启停，
     * 避免启动失败后每秒反复重试刷屏。 */
    g_running = 1;
    while (g_running)
    {
        sleep(1);

        if (g_reqRun != g_lastReq)
        {
            if (g_reqRun)
                daq_capture_start();
            else
                daq_capture_stop();
            g_lastReq = g_reqRun;
        }

        /* 启停操作结束后检查接收状态；正常停止时检查函数直接返回。
         * sleep和SDK启停耗时使检查间隔约为1秒，并非严格实时定时。 */
        daq_check_capture_health();
        /* 工作线程只登记内存事件；主线程释放各采集锁后统一输出异常。 */
        if (g_captureRunning) {
            daq_events_flush(0);
        }

    }

    daq_capture_stop();
    daq_widget_deinit();

    return 0;
}

/* Private functions definition ----------------------------------------------*/
static T_DjiReturnCode DjiUser_PrepareSystemEnvironment(void)
{
    T_DjiReturnCode returnCode;
    T_DjiOsalHandler osalHandler = {
        .TaskCreate = Osal_TaskCreate,
        .TaskDestroy = Osal_TaskDestroy,
        .TaskSleepMs = Osal_TaskSleepMs,
        .MutexCreate = Osal_MutexCreate,
        .MutexDestroy = Osal_MutexDestroy,
        .MutexLock = Osal_MutexLock,
        .MutexUnlock = Osal_MutexUnlock,
        .SemaphoreCreate = Osal_SemaphoreCreate,
        .SemaphoreDestroy = Osal_SemaphoreDestroy,
        .SemaphoreWait = Osal_SemaphoreWait,
        .SemaphoreTimedWait = Osal_SemaphoreTimedWait,
        .SemaphorePost = Osal_SemaphorePost,
        .Malloc = Osal_Malloc,
        .Free = Osal_Free,
        .GetRandomNum = Osal_GetRandomNum,
        .GetTimeMs = Osal_GetTimeMs,
        .GetTimeUs = Osal_GetTimeUs,
    };

    T_DjiLoggerConsole printConsole = {
        .func = DjiUser_PrintConsole,
        .consoleLevel = DJI_LOGGER_CONSOLE_LOG_LEVEL_INFO,
        .isSupportColor = true,
    };

    T_DjiHalUsbBulkHandler usbBulkHandler = {
        .UsbBulkInit = HalUsbBulk_Init,
        .UsbBulkDeInit = HalUsbBulk_DeInit,
        .UsbBulkWriteData = HalUsbBulk_WriteData,
        .UsbBulkReadData = HalUsbBulk_ReadData,
        .UsbBulkGetDeviceInfo = HalUsbBulk_GetDeviceInfo,
    };

    returnCode = DjiPlatform_RegOsalHandler(&osalHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        printf("register osal handler error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    returnCode = DjiLogger_AddConsole(&printConsole);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        printf("add printf console error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    returnCode = DjiPlatform_RegHalUsbBulkHandler(&usbBulkHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        printf("register hal usb bulk handler error");
        return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
    }

    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode DjiUser_FillInUserInfo(T_DjiUserInfo *userInfo)
{
    if (userInfo == NULL)
    {
        return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
    }

    memset(userInfo->appName, 0, sizeof(userInfo->appName));
    memset(userInfo->appId, 0, sizeof(userInfo->appId));
    memset(userInfo->appKey, 0, sizeof(userInfo->appKey));
    memset(userInfo->appLicense, 0, sizeof(userInfo->appLicense));
    memset(userInfo->developerAccount, 0, sizeof(userInfo->developerAccount));
    memset(userInfo->baudRate, 0, sizeof(userInfo->baudRate));

    if (!strcmp(USER_APP_ID, "your_app_id") ||
        !strcmp(USER_APP_KEY, "your_app_key") ||
        !strcmp(USER_APP_LICENSE, "your_app_license"))
    {
        USER_LOG_ERROR(
            "Please fill App ID / Key / License in dji_sdk_app_info.h");
        sleep(1);
        return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
    }

    strncpy(userInfo->appName, USER_APP_NAME, sizeof(userInfo->appName) - 1);
    memcpy(userInfo->appId, USER_APP_ID, USER_UTIL_MIN(sizeof(userInfo->appId), strlen(USER_APP_ID)));
    memcpy(userInfo->appKey, USER_APP_KEY, USER_UTIL_MIN(sizeof(userInfo->appKey), strlen(USER_APP_KEY)));
    memcpy(userInfo->appLicense, USER_APP_LICENSE,
           USER_UTIL_MIN(sizeof(userInfo->appLicense), strlen(USER_APP_LICENSE)));
    strncpy(userInfo->developerAccount, USER_DEVELOPER_ACCOUNT, sizeof(userInfo->developerAccount) - 1);
    memcpy(userInfo->baudRate, USER_BAUD_RATE, USER_UTIL_MIN(sizeof(userInfo->baudRate), strlen(USER_BAUD_RATE)));

    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode DjiUser_PrintConsole(const uint8_t *data, uint16_t dataLen)
{
    USER_UTIL_UNUSED(dataLen);

    printf("%s", data);

    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static void DjiUser_NormalExitHandler(int signalNum)
{
    USER_UTIL_UNUSED(signalNum);
    /* 优雅退出：置标志让主循环收尾（flush 视频数据后退出），而非直接 exit */
    g_running = 0;
}

/* 遥控器开关回调（运行在 SDK 回调线程）：只记录期望状态，不在回调里做可能阻塞
 * 数秒的启停操作（L3 的 MOP 连接含 3×3s 重试），真正启停交给 main 主循环执行。 */
static void daq_request_start(void)
{
    g_reqRun = 1;
}

static void daq_request_stop(void)
{
    g_reqRun = 0;
}

/* 主线程调用：检查首次无数据和运行中接收超时。
 * 本函数只判断接收是否持续，不判断数据内容或写盘是否正确。 */
static void daq_check_capture_health(void)
{
    /*
     * 开发阶段暂定门限，单位为微秒。
     * 首次等待允许初始化、连接等耗时；收到过数据后使用接收超时门限。
     * 这些数值不是同步精度指标，必须根据真机情况调整。
     */
    /* 首次等待：视频/位置/姿态10秒，L3连接等待30秒；
     * 收到过数据后：各路连续3秒无新接收事件才告警。 */
    static const struct {
        const char *name;
        uint64_t startup_timeout_us;
        uint64_t receive_timeout_us;
    } rules[DAQ_HEALTH_COUNT] = {
        {"FPV",      10000000ULL, 3000000ULL},
        {"POSITION", 10000000ULL, 3000000ULL},
        {"ATTITUDE", 10000000ULL, 3000000ULL},
        {"L3",       30000000ULL, 3000000ULL}
    };

    struct timespec ts;
    uint64_t now_us;
    unsigned int i;

    /* 主动停止期间，不检查接收超时。 */
    if (!g_captureRunning)
        return;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        if (!g_health_clock_failed) {
            USER_LOG_ERROR("capture health: read monotonic clock failed");
            daq_log_write(DAQ_LOG_ERROR, "HEALTH", "CLOCK_READ_FAILED",
                          "cannot check receive timeouts");
            g_health_clock_failed = 1;
        }
        return;
    }

    now_us = (uint64_t)ts.tv_sec * 1000000ULL +
             (uint64_t)ts.tv_nsec / 1000ULL;

    /* 只为之前发生的读钟错误输出一次恢复，不打印日常正常状态。 */
    if (g_health_clock_failed) {
        USER_LOG_INFO("capture health: monotonic clock read recovered");
        daq_log_write(DAQ_LOG_RECOVERED, "HEALTH", "CLOCK_READ_RECOVERED",
                      "receive timeout checks resumed");
        g_health_clock_failed = 0;
    }

    for (i = 0; i < (unsigned int)DAQ_HEALTH_COUNT; ++i) {
        DaqHealthSnapshot snapshot;
        uint64_t reference_us;
        uint64_t timeout_us;
        uint64_t silence_us;

        if (daq_health_snapshot((DaqHealthChannel)i, &snapshot) != 0)
            continue;

        /* 启动失败或主动取消监测的通道，不按断流处理。 */
        if (!snapshot.enabled) {
            g_health_warned[i] = 0;
            continue;
        }

        if (snapshot.received) {
            /* 曾经收到过数据：检查距离最后接收过去了多久。 */
            reference_us = snapshot.last_receive_us;
            timeout_us = rules[i].receive_timeout_us;
        } else {
            /* 从未收到数据：检查从开始等待过去了多久。 */
            reference_us = snapshot.watch_start_us;
            timeout_us = rules[i].startup_timeout_us;
        }

        /*
         * now_us在取快照之前读取。
         * 快照可能包含随后刚到达的数据，其时间会稍大于now_us。
         * 本轮跳过，避免无符号减法下溢造成错误告警。
         */
        if (now_us < reference_us)
            continue;

        silence_us = now_us - reference_us;

        if (silence_us >= timeout_us) {
            if (!g_health_warned[i]) {
                USER_LOG_WARN(
                    "capture health: %s %s, silence_us=%llu, "
                    "receive_count=%llu",
                    rules[i].name,
                    snapshot.received ?
                        "receive timeout" : "no first data",
                    (unsigned long long)silence_us,
                    (unsigned long long)snapshot.receive_count);

                /* 快照已释放监测锁，避免持监测锁进行磁盘IO。
                 * 写日志仍可能耗时，因此不放在采集回调中。 */
                daq_log_write(DAQ_LOG_WARNING, rules[i].name,
                              snapshot.received ? "RX_TIMEOUT" : "NO_FIRST_DATA",
                              "silence_us=%llu receive_count=%llu",
                              (unsigned long long)silence_us,
                              (unsigned long long)snapshot.receive_count);
                g_health_warned[i] = 1;
            }
        } else if (g_health_warned[i] && snapshot.received) {
            /* 必须实际收到数据且接收年龄回到门限内，才认为接收恢复。 */
            USER_LOG_INFO(
                "capture health: %s receive recovered, receive_count=%llu",
                rules[i].name,
                (unsigned long long)snapshot.receive_count);

            daq_log_write(DAQ_LOG_RECOVERED, rules[i].name, "RX_RECOVERED",
                          "receive_count=%llu",
                          (unsigned long long)snapshot.receive_count);
            g_health_warned[i] = 0;
        }
    }
}

/* 启动三路采集：每次新建一个架次目录，避免停止后重启覆盖上一架数据。
 * 三路相互独立：任一路失败只告警，不中止其它路；各 stop() 内部按 started 标志
 * 保护，未启动成功的模块收尾时安全跳过。已在运行则直接返回 0。 */
static int daq_capture_start(void)
{
    int fpv_ok = 0, pose_ok = 0, lidar_ok = 0;

    if (g_captureRunning)
        return 0;

    if (daq_events_stop_unsafe() || daq_log_session_open()) {
        /* 上一次启动失败也可能发生join失败；此时同样不能清空事件后重启。 */
        USER_LOG_ERROR("Previous capture thread state unknown; restart process after inspection");
        return -1;
    }

    if (make_sortie_dir(g_sortie_dir, sizeof(g_sortie_dir)) != 0)
    {
        USER_LOG_ERROR("Create sortie directory error");
        daq_widget_set_status("数据采集：启动失败（建目录），请重新拨动开关");
        return -1;
    }

    /* 新架次重新登记，不能沿用上一架次的接收时间或告警状态。
     * 必须在各路start之前执行，且上一架次的回调和线程应已停止。 */
    daq_health_reset();
    daq_events_reset();
    memset(g_health_warned, 0, sizeof(g_health_warned));
    g_health_clock_failed = 0;

    /* 在数据源启动前创建日志线程和固定队列；第一次事件才创建capture.log。
     * 准备失败仍可采集，但必须明确提示本架次无法完整保存异常证据。 */
    if (daq_log_begin(g_sortie_dir) != 0)
        USER_LOG_ERROR("Cannot prepare capture log: %s", strerror(errno));

    fpv_ok = (liveview_capture_start(g_sortie_dir) == 0);
    if (!fpv_ok) {
        USER_LOG_WARN("Start FPV capture error, continue without FPV");
        daq_log_write(DAQ_LOG_ERROR, "FPV", "START_FAILED",
                      "start returned failure; see module console diagnostics");
    }

    pose_ok = (pose_capture_start(g_sortie_dir) == 0);
    if (!pose_ok) {
        USER_LOG_WARN("Start pose capture error, continue without pose");
        daq_log_write(DAQ_LOG_ERROR, "POSE", "START_FAILED",
                      "start returned failure; see module console diagnostics");
    }

    /* L3 点云还依赖飞机侧 SD 卡与 MOP 服务，同属可选，失败不中止其它路 */
    lidar_ok = (lidar_capture_start(g_sortie_dir) == 0);
    if (!lidar_ok) {
        USER_LOG_WARN("Start L3 lidar capture error, continue without lidar");
        daq_log_write(DAQ_LOG_ERROR, "L3", "START_FAILED",
                      "start returned failure; see module console diagnostics");
    }

    if (!fpv_ok && !pose_ok && !lidar_ok) {
        /* 三路都未启动时不能显示运行中。失败清理由各模块完成，事件仍要落盘。 */
        daq_events_flush(1);
        /* join失败可能仍有生产者，不能关闭其日志入口或允许下一架次重置。 */
        if (daq_events_stop_unsafe()) {
            g_captureRunning = 1;
            daq_widget_set_status("数据采集：线程状态未知，请检查并重启程序");
            return -1;
        }
        if (daq_log_end() != 0) USER_LOG_ERROR("Capture log incomplete");
        daq_widget_set_status("数据采集：三路启动均失败，请检查capture.log并重新拨动开关");
        return -1;
    }

    g_captureRunning = 1;
    daq_widget_set_status("数据采集：运行中\nFPV=%s pose=%s L3=%s\n目录 %s",
                          fpv_ok ? "on" : "off", pose_ok ? "on" : "off",
                          lidar_ok ? "on" : "off", g_sortie_dir);
    return 0;
}

/* 终止三路采集并落盘收尾（逆序：L3 -> pose -> FPV）。未在运行则直接返回。 */
static void daq_capture_stop(void)
{
    if (!g_captureRunning)
        return;

    lidar_capture_stop();
    pose_capture_stop();
    liveview_capture_stop();

    /* 线程已结束后，补记写盘/关闭错误及重复错误的最终次数，再关闭日志。 */
    daq_events_flush(1);

    if (daq_events_stop_unsafe()) {
        /* join失败的模块保留其文件，不重置本次会话，也不允许新架次覆盖共享状态。
         * 当前流程无法安全确认该线程状态，需要检查错误后重新启动进程。 */
        USER_LOG_ERROR("Capture shutdown incomplete: thread join failed; restart process after inspection");
        daq_widget_set_status("数据采集：停止未完成，线程状态未知，请检查并重启程序");
        return;
    }

    /* 所有生产者退出后关闭日志入口，唤醒消费者排空并join，最后关闭文件。
     * 正常停止本身不生成事件；无异常仍不产生capture.log。 */
    if (daq_log_end() != 0)
        USER_LOG_ERROR("Capture log incomplete; check stderr diagnostics");

    g_captureRunning = 0;
    daq_widget_set_status("数据采集：已停止");
}

/* 创建本次采集专用目录：
 * 优先使用 ./sortie_YYYYMMDD_HHMMSS；
 * 已存在则追加_001至_999，绝不复用已有目录。
 * 目录名写入out（含末尾NUL），成功返回0，失败返回-1。 */
static int make_sortie_dir(char *out, size_t out_len)
{
    time_t t;
    struct tm *lt;
    char prefix[64];//永远保存基础名字比如：./sortie_20261021_194434
    unsigned int attempt;
    int count;
    if (!out || out_len < 32)//参数检查后，清空输出路径
        return -1;
    out[0] = '\0';
    t = time(NULL);
    if (t == (time_t)-1)
    {
        fprintf(stderr, "Get sortie directory time failed\n");
        return -1;
    }
    lt = localtime(&t);
    if (!lt)
        return -1;

    count = snprintf(prefix, sizeof(prefix),
                 "./sortie_%04d%02d%02d_%02d%02d%02d",
                 lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday,
                 lt->tm_hour, lt->tm_min, lt->tm_sec);

    if (count < 0 || (size_t)count >= sizeof(prefix))
    {
        fprintf(stderr, "Sortie directory name too long\n");
        return -1;
    }
    /* 基础名字和_001至_999，最多尝试1000个名字。 */
    for (attempt = 0; attempt < 1000; ++attempt)
    {
        if (attempt == 0)
        {
            count = snprintf(out, out_len, "%s", prefix);
        }
        else
        {
            count = snprintf(out, out_len,"%s_%03u", prefix, attempt);
        }
        /* 不能使用被截断的路径。 */
        if (count < 0 || (size_t)count >= out_len)
        {
            fprintf(stderr, "Sortie directory path too long\n");
            out[0] = '\0';
            return -1;
        }

        /* 创建成功就返回，不再尝试其他名字。 */
        if (mkdir(out, 0755) == 0) {
            return 0;
        }

        /* 只有重名才继续；其他错误直接退出。 */
        if (errno != EEXIST) {
            perror("Create sortie directory");
            out[0] = '\0';
            return -1;
        }
    }

    /* 所有候选名字都已存在。 */
    fprintf(stderr, "Too many sortie directory name conflicts\n");
    out[0] = '\0';
    return -1;
}

/****************** (C) COPYRIGHT DJI Innovations *****END OF FILE****/
