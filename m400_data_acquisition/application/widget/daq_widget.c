#include "daq_widget.h"
#include <dji_widget.h>
#include <dji_logger.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <pthread.h>
#include <unistd.h>

#define WIDGET_SWITCH_INDEX 7
#define WIDGET_DIR_LEN 256

static DaqWidgetStartCb s_startCb = NULL;
static DaqWidgetStopCb s_stopCb = NULL;

/* 遥控器侧开关的“当前值”，GetWidgetValue 时回给遥控器，让它显示正确状态 */
static int32_t s_switchValue = DJI_WIDGET_SWITCH_STATE_OFF;

/* 浮窗文本：写入方(采集侧)与上报线程之间用互斥锁保护 */
static pthread_mutex_t s_statusMutex = PTHREAD_MUTEX_INITIALIZER;
static char s_statusText[DJI_WIDGET_FLOATING_WINDOW_MSG_MAX_LEN] = "数据采集：未启动";

static volatile int s_statusThreadRun = 0;
static pthread_t s_statusThread;

static T_DjiReturnCode DaqWidget_SetWidgetValue(E_DjiWidgetType type, uint32_t index,
                                                int32_t value, void *userData);
static T_DjiReturnCode DaqWidget_GetWidgetValue(E_DjiWidgetType type, uint32_t index,
                                                int32_t *value, void *userData);
static void *status_thread(void *arg);

/* 只需一个开关控件，索引必须与 widget_config.json 中一致 */
static const T_DjiWidgetHandlerListItem s_handlerList[] = {
    {WIDGET_SWITCH_INDEX, DJI_WIDGET_TYPE_SWITCH,
     DaqWidget_SetWidgetValue, DaqWidget_GetWidgetValue, NULL},
};

int daq_widget_init(const char *widgetDir, DaqWidgetStartCb startCb, DaqWidgetStopCb stopCb)
{
    T_DjiReturnCode rc;
    char path[WIDGET_DIR_LEN];

    if (!widgetDir)
        return -1;
    s_startCb = startCb;
    s_stopCb = stopCb;

    /* 1) 初始化 widget 模块 */
    rc = DjiWidget_Init();
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("DjiWidget_Init error 0x%08X", (unsigned)rc);
        return -1;
    }

    /* 2) 注册 UI 配置目录：中文/英文各一份，大屏遥控器 = BIG_SCREEN */
    snprintf(path, sizeof(path), "%s/cn_big_screen", widgetDir);
    rc = DjiWidget_RegDefaultUiConfigByDirPath(path); /* 兜底默认（语言/尺寸没覆盖时用） */
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("reg default ui config error 0x%08X (%s)", (unsigned)rc, path);
        return -1;
    }
    DjiWidget_RegUiConfigByDirPath(DJI_MOBILE_APP_LANGUAGE_CHINESE,
                                   DJI_MOBILE_APP_SCREEN_TYPE_BIG_SCREEN, path);

    snprintf(path, sizeof(path), "%s/en_big_screen", widgetDir);
    DjiWidget_RegUiConfigByDirPath(DJI_MOBILE_APP_LANGUAGE_ENGLISH,
                                   DJI_MOBILE_APP_SCREEN_TYPE_BIG_SCREEN, path);

    /* 3) 注册控件回调表 */
    rc = DjiWidget_RegHandlerList(s_handlerList,
                                  sizeof(s_handlerList) / sizeof(T_DjiWidgetHandlerListItem));
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)
    {
        USER_LOG_ERROR("reg widget handler list error 0x%08X", (unsigned)rc);
        return -1;
    }

    /* 4) 起状态上报线程 */
    s_statusThreadRun = 1;
    if (pthread_create(&s_statusThread, NULL, status_thread, NULL) != 0)
    {
        USER_LOG_ERROR("create widget status thread error");
        s_statusThreadRun = 0;
        return -1;
    }

    USER_LOG_INFO("widget ready: switch index %d, dir %s", WIDGET_SWITCH_INDEX, widgetDir);
    return 0;
}

void daq_widget_deinit(void)
{
    s_statusThreadRun = 0;
    pthread_join(s_statusThread, NULL);
}

void daq_widget_set_status(const char *fmt, ...)
{
    va_list ap;
    pthread_mutex_lock(&s_statusMutex);
    va_start(ap, fmt);
    // 这里只更新文本不立即发送
    vsnprintf(s_statusText, sizeof(s_statusText), fmt, ap);
    va_end(ap);
    pthread_mutex_unlock(&s_statusMutex);
}

/* ---- 回调：遥控器操作入口 ---- */
static T_DjiReturnCode DaqWidget_SetWidgetValue(E_DjiWidgetType type, uint32_t index,
                                                int32_t value, void *userData)
{
    (void)userData;
    if (type == DJI_WIDGET_TYPE_SWITCH && index == WIDGET_SWITCH_INDEX)
    {
        s_switchValue = value;
        if (value == DJI_WIDGET_SWITCH_STATE_ON)
        {
            USER_LOG_INFO("widget: switch ON  -> start acquisition");
            daq_widget_set_status("数据采集：启动中...");
            if (s_startCb)
                s_startCb();
        }
        else
        {
            USER_LOG_INFO("widget: switch OFF -> stop acquisition");
            if (s_stopCb)
                s_stopCb();
        }
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode DaqWidget_GetWidgetValue(E_DjiWidgetType type, uint32_t index,
                                                int32_t *value, void *userData)
{
    (void)userData;
    (void)type;
    *value = s_switchValue; /* 遥控器查询时回给它的，决定开关显示为开还是关 */
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

/* ---- 上报线程：周期把状态文字推到遥控器浮窗 ---- */
static void *status_thread(void *arg)
{
    char buf[DJI_WIDGET_FLOATING_WINDOW_MSG_MAX_LEN];
    (void)arg;
    while (s_statusThreadRun)
    {
        pthread_mutex_lock(&s_statusMutex);
        snprintf(buf, sizeof(buf), "%s", s_statusText);
        pthread_mutex_unlock(&s_statusMutex);
        DjiWidgetFloatingWindow_ShowMessage(buf); /* 带宽上限 2KB/s，别刷太快 */
        usleep(500 * 1000);                       /* 500ms 一次足够 */
    }
    return NULL;
}