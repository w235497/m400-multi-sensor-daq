#include "capture_health.h"

#include <pthread.h>
#include <string.h>

/* 四路状态共用一把锁。
 * 锁内只操作少量内存，不调用SDK、不写文件。 */
static pthread_mutex_t g_health_mtx = PTHREAD_MUTEX_INITIALIZER;//状态锁

/* 数组下标对应 DaqHealthChannel。 */
static DaqHealthSnapshot g_health[DAQ_HEALTH_COUNT];//创建四份状态

/* 防止错误的通道编号造成数组越界。 */
static int channel_is_valid(DaqHealthChannel channel)//检查通道是否合法
{
    return (unsigned int)channel < (unsigned int)DAQ_HEALTH_COUNT;
}

/* 清空上一架次的状态。
 * 必须在上一架次完全停止后、下一架次启动前调用。 */
void daq_health_reset(void)
{
    /*enabled         = 0
    received        = 0
    watch_start_us  = 0
    last_receive_us = 0
    receive_count   = 0*/
    pthread_mutex_lock(&g_health_mtx);

    memset(g_health, 0, sizeof(g_health));

    pthread_mutex_unlock(&g_health_mtx);
}

/* 开始监测一路数据。 */
void daq_health_watch(DaqHealthChannel channel, uint64_t now_us)
{
    //channel:表示开始监测哪一路。 now_us:表示开始监测的本地单调钟时间，单位微妙
    if (!channel_is_valid(channel) || now_us == 0)
        return;

    pthread_mutex_lock(&g_health_mtx);

    /* 本次监测重新计时，不沿用此前的接收记录。 */
    memset(&g_health[channel], 0, sizeof(g_health[channel]));//清空原有状态

    g_health[channel].enabled = 1;//开始监测
    g_health[channel].watch_start_us = now_us;//保存监测起点

    pthread_mutex_unlock(&g_health_mtx);
}

/* 收到一次数据，只更新接收状态。 */
void daq_health_note_receive(DaqHealthChannel channel, uint64_t now_us)//登记一次接收
{
    if (!channel_is_valid(channel) || now_us == 0)
        return;

    pthread_mutex_lock(&g_health_mtx);

    /* 正常停止后到达的回调，不再计入监测。 */
    if (g_health[channel].enabled)//检查是否还在监测
    {
        if (!g_health[channel].received ||
            now_us > g_health[channel].last_receive_us) {
            g_health[channel].last_receive_us = now_us;//判断是否应该更新最后的接收时间
        }

        g_health[channel].received = 1;
        g_health[channel].receive_count++;
    }

    pthread_mutex_unlock(&g_health_mtx);
}

/* 正常停止时取消监测，但保留接收统计供查看。 */
void daq_health_unwatch(DaqHealthChannel channel)
{
    if (!channel_is_valid(channel))
        return;

    pthread_mutex_lock(&g_health_mtx);

    g_health[channel].enabled = 0;

    pthread_mutex_unlock(&g_health_mtx);
}

/* 复制状态，让主线程在锁外进行超时判断和日志操作。 */
int daq_health_snapshot(DaqHealthChannel channel,DaqHealthSnapshot *out)//读取状态副本
{
    if (!channel_is_valid(channel) || !out)
        return -1;

    pthread_mutex_lock(&g_health_mtx);

    *out = g_health[channel];

    pthread_mutex_unlock(&g_health_mtx);

    return 0;
}
