#ifndef DAQ_WIDGET_H
#define DAQ_WIDGET_H

#ifdef __cplusplus
extern "C" {
#endif

/* 采集启停回调：遥控器开关拨动时由本模块调用，实际动作交给 main.c */
typedef void (*DaqWidgetStartCb)(void);
typedef void (*DaqWidgetStopCb)(void);

/* 初始化自定义控件服务。必须在 DjiCore_Init 之后、DjiCore_ApplicationStart 之前调用。
 * widgetDir：widget_file 所在根目录（其下含 cn_big_screen/、en_big_screen/）。
 * 返回 0 成功，非 0 失败。 */
int daq_widget_init(const char *widgetDir, DaqWidgetStartCb startCb, DaqWidgetStopCb stopCb);

/* 更新要显示到遥控器浮窗的文本（printf 风格），线程安全 */
void daq_widget_set_status(const char *fmt, ...);

/* 终止状态上报线程（可选，退出前调用） */
void daq_widget_deinit(void);

#ifdef __cplusplus
}
#endif
#endif /* DAQ_WIDGET_H */