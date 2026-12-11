# M400 Multi-Sensor Time-Synchronized Data Acquisition System

面向无人机点云处理与三维重建场景，在 ARM64 Linux（妙算 3 / Manifold 3）机载平台上基于 DJI Payload SDK 实现的多传感器同步采集与高可靠落盘系统，支持 **禅思 L3 激光雷达点云**、**50Hz 飞控位姿**、**FPV H.264 视频流** 三路异构数据并行采集。

> 说明：本仓库仅包含应用层核心源码与离线回归测试；DJI 闭源 `psdk_lib` 及开发者账号凭证未纳入版本控制，真机编译前请将 PSDK 官方库置于上级目录并在 `application/dji_sdk_app_info.h` 中填入对应信息。

---

## 目录结构

```text
.
├── m400_data_acquisition/
│   ├── CMakeLists.txt
│   ├── build.sh
│   ├── daq_config.conf              # 采集参数与门限配置
│   └── application/
│       ├── main.c                   # 主循环、架次目录管理、边沿启停调度
│       ├── dji_sdk_app_info.h       # SDK 凭证占位模板
│       ├── widget/
│       │   └── daq_widget.{c,h}     # 遥控器开关控件（仅置位请求标志）
│       ├── capture/
│       │   ├── lidar_capture.{c,h}  # L3 点云 MOP 通道接收（512KB 缓冲 + 重连）
│       │   ├── pose_capture.{c,h}   # 50Hz 位置/姿态合成、跳变诊断、44B 小端落盘
│       │   ├── liveview_capture.{c,h} # FPV H.264 跨块 NAL 切帧与帧级时间索引
│       │   └── capture_health.{c,h} # 首次无数据/运行中断流超时监测与恢复
│       └── core/
│           ├── timebase.{c,h}       # 跨源时间基准对齐（64 组最小延迟基线）
│           ├── capture_log.{c,h}    # 1024 槽位零 malloc 分组配额异步日志池
│           ├── capture_events.{c,h} # 分层异常事件记录与防重入保护
│           ├── capture_io.{c,h}     # 安全写盘与显式小端二进制序列化
│           ├── h264_sps.{c,h}       # H.264 SPS 指数哥伦布旁路解析
│           └── config.{c,h}         # 配置文件解析
└── offline_tests/                   # 脱离真机的 Mock SDK + ASan/UBSan 回归测试（48 组）
    ├── video_regression.py          # 视频扩容/回绕/NAL 切帧（16 组）
    ├── test_sps.py                  # SPS 解析与 10 万次畸形输入模糊测试（6 组）
    ├── test_pose.py                 # 位姿跳变与时间戳逆序（4 组）
    ├── test_lidar.py                # L3 MOP 重连与故障注入（9 组）
    └── test_log_batch.py            # 并发日志配额、丢弃区间与批量刷盘（13 组）
```

---

## 核心模块设计

### 1. 三路异构数据实时采集
- **激光雷达点云（`lidar_capture.c`）**：通过 `UNRELIABLE` MOP 通道（512KB 单包缓冲）阻塞收包，针对启动瞬态错误实现自动重试与断连重连；按 `[mono_us 8B][len 4B][原始 payload]` 双时域格式写入 `pcsub_mission.bin`，同时保留到达单调钟与传感器原始包头。
- **飞控位姿合成（`pose_capture.c`）**：50Hz 订阅 `POSITION_FUSED` 与 `QUATERNION`，四元数转 ZYX 欧拉角并在 `100ms` 新鲜度窗口内合成 `44B` 定长显式小端记录（消除结构体对齐与字节序依赖）。基于 Haversine 球面距离与实际采样间隔做动态速度门限跳变诊断，严格遵循 `record_only` 原则仅异步告警、绝不篡改原始观测。
- **FPV 视频切帧（`liveview_capture.c` / `h264_sps.c`）**：回调仅打单调钟并入有界队列（上限 `64MB`），独立写线程运行跨回调块的逐字节 NAL 起始码状态机，按 VCL slice 切帧并标记 IDR 关键帧，帧拼接缓冲支持 `8 -> 16 -> 32MB` 安全扩容，同步产出 `video.h264` 与帧级时间索引 `frames.csv`；旁路解析 SPS 获取分辨率与 profile/level 快照。

### 2. 跨源时间基准对齐
- **问题背景**：FPV 视频与 L3 外层头取自 Linux 内核 `CLOCK_MONOTONIC`，飞控位姿回调时间戳来自 PSDK 本地时域，直接对齐存在数十毫秒偏移。
- **已落地基线（`timebase.c`）**：处理 SDK 毫秒/微秒字段冗余防翻倍；取前 64 组样本的 `max(P - R)` 对应最小传输延迟样本，结合 `5ms` 极差门限锁定静态偏移，统一回填待定缓冲并以 `DAQ_POSE_FLAG_TIME_SYNCED` 隔离标记。
- **演进方向（PPS 上升沿动态对齐）**：针对静态基线无法消除恒定传输延迟底噪与长时晶振温漂的问题，已设计基于同一 PPS 秒脉冲上升沿成对锁存 `(P₀, M₀)` 并结合 `DjiTimeSync` 校验的动态映射方案（`M = M₀ + (P - P₀)`），待上真机实测验证。

### 3. 高可靠工程底座
- **零 `malloc` 异步日志池（`capture_log.c`）**：预分配 1024 槽位静态空闲链表，按 `FPV / POSE / L3 / SYSTEM` 分组设置独立保底配额与共享池；写线程在锁内 `O(1)` 摘取最多 32 个槽位索引，锁外拷贝并批量 `fflush`，队列满时记录精确丢弃区间 `first_seq..last_seq`，零异常不创建空文件。
- **快速熔断与内存安全**：任一路遇短写、缓冲越界或丢块立即中止该路后续写入，杜绝拼接伪连续流；`pthread_join` 失败置位保护防止释放共享缓冲引发 UAF。

---

## 离线回归测试

无需连接真机与 DJI 账号，使用 Mock SDK 与 Clang `AddressSanitizer` / `UndefinedBehaviorSanitizer` 覆盖 5 套共 **48 组**核心边界与故障注入测试，全部零报错通过：

| 测试套件 | 脚本 | 用例数 | 覆盖重点 |
| :--- | :--- | :---: | :--- |
| 视频切帧与缓冲扩容 | `offline_tests/video_regression.py` | 16 | 跨块起始码、8→16→32MB 扩容、长度回绕保护 |
| SPS 解析与模糊测试 | `offline_tests/test_sps.py` | 6 | 指数哥伦布解码、10 万次畸形字节流 Fuzz |
| 位姿合成与跳变诊断 | `offline_tests/test_pose.py` | 4 | 欧拉角转换、逆序时间戳、球面距离跳变告警 |
| 点云接收与故障注入 | `offline_tests/test_lidar.py` | 9 | `0xD4` 初始化重试、断连重连、短写熔断 |
| 异步日志池并发压测 | `offline_tests/test_log_batch.py` | 13 | 四组保底配额、锁外 32 条批刷、丢弃区间统计 |
