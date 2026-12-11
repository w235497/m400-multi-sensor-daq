/**
 * @file    config.c
 * @brief   运行时配置实现：读 key=value 纯文本，覆盖默认值。
 */

#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 内置默认配置（静态初始化，即使不 load 也始终有效） */
static DaqConfig g_cfg = {
    .lidar_mount_pos         = 2,
    .lidar_channel_id        = 49154,
    .lidar_connect_retry     = 3,
    .lidar_connect_wait_ms   = 3000,
    .lidar_init_retry        = 12,
    .pose_attitude_fresh_us  = 100000,
    .timebase_jitter_limit_us = 5000,
    .pose_jump_max_speed_mps = 6,
    .pose_jump_tolerance_mm = 3000,
};

const DaqConfig *daq_config_get(void)
{
    return &g_cfg;
}

/* 匹配key并写入：1已应用，0未知，-1为新增跳变参数越界（保留旧值）。 */
static int apply_key(const char *key, int value)
{
    if (!strcmp(key, "lidar_mount_pos")) {
        g_cfg.lidar_mount_pos = value;
    } else if (!strcmp(key, "lidar_channel_id")) {
        g_cfg.lidar_channel_id = value;
    } else if (!strcmp(key, "lidar_connect_retry")) {
        g_cfg.lidar_connect_retry = value;
    } else if (!strcmp(key, "lidar_connect_wait_ms")) {
        g_cfg.lidar_connect_wait_ms = value;
    } else if (!strcmp(key, "lidar_init_retry")) {
        g_cfg.lidar_init_retry = value;
    } else if (!strcmp(key, "pose_attitude_fresh_us")) {
        g_cfg.pose_attitude_fresh_us = value;
    } else if (!strcmp(key, "pose_jump_max_speed_mps")) {
        if (value <= 0 || value > 100) return -1;
        g_cfg.pose_jump_max_speed_mps = value;
    } else if (!strcmp(key, "pose_jump_tolerance_mm")) {
        if (value < 0 || value > 100000) return -1;
        g_cfg.pose_jump_tolerance_mm = value;
    } else if (!strcmp(key, "timebase_jitter_limit_us")) {
        g_cfg.timebase_jitter_limit_us = value;
    } else {
        return 0;
    }
    return 1;
}

int daq_config_load(const char *path)
{
    FILE *fp;
    char line[256];
    int lineno = 0;

    if (!path || !*path) return -1;
    fp = fopen(path, "r");
    if (!fp) return -1;

    while (fgets(line, sizeof(line), fp)) {
        char *p = line;
        char *eq, *end, *value_start;
        int value;

        lineno++;

        while (*p == ' ' || *p == '\t') p++;             /* 去前导空白 */
        if (*p == '\0' || *p == '\n' || *p == '#') continue; /* 空行/注释 */

        end = p + strlen(p);
        while (end > p && (end[-1] == '\n' || end[-1] == '\r' ||
                           end[-1] == ' ' || end[-1] == '\t')) {
            *--end = '\0';                               /* 去行尾杂符 */
        }

        eq = strchr(p, '=');
        if (!eq) {
            printf("config: line %d missing '=' -> skipped\n", lineno);
            continue;
        }
        /* 必须先保存真正等号后的地址；修剪key时eq会向左移动。
         * 否则 key = value 形式会从错误位置读值，使新增跳变门限失效。 */
        value_start = eq + 1;
        *eq = '\0';
        while (eq > p && (eq[-1] == ' ' || eq[-1] == '\t')) *--eq = '\0'; /* key 去尾空白 */

        {
            char *v = value_start;
            while (*v == ' ' || *v == '\t') v++;         /* value 去前导空白 */
            value = (int) strtol(v, NULL, 0);
        }

        int applied = apply_key(p, value);
        if (applied > 0) {
            printf("config: %s = %d\n", p, value);
        } else if (applied < 0) {
            printf("config: line %d invalid value for %s -> previous value retained\n", lineno, p);
        } else {
            printf("config: line %d unknown key '%s' -> ignored\n", lineno, p);
        }
    }

    fclose(fp);
    return 0;
}
/************************ (C) COPYRIGHT DJI Innovations *******END OF FILE******/