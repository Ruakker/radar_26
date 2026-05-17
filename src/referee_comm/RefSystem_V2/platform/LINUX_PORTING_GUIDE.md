# RefSystem_V2 Linux 移植指南

## 概述

本适配层将 RT-Thread API 映射为 POSIX 实现，使 RefSystem_V2 裁判系统库可在 Linux 上编译运行。核心思路：通过 `-I` include 路径劫持，让库代码 include `<rtthread.h>` 时实际加载我们的 POSIX shim 头文件，**无需修改库的业务逻辑代码**。

## 需要复制的文件

```
platform/
├── rtthread_posix.h      # RT-Thread 类型/宏/API 声明（核心头文件）
├── rtthread_posix.c      # 所有 RT-Thread API 的 POSIX 实现
├── rtthread.h            # shim 头文件，include 它时实际加载 rtthread_posix.h
├── rtdevice.h            # 同上
├── board.h               # 同上
└── CMakeLists.txt        # 构建系统
```

## 对原库的修改（最小化）

仅修改了 3 个头文件的 `#ifdef` 分支，业务逻辑零改动：

| 文件 | 修改内容 |
|------|----------|
| `RefDrv/HRef_ID.h` | `#ifdef __arm__` / `#elif __linux__` 分支 include 适配层 |
| `RefDrv/drv_RefReceive.h` | Linux 下 `#pragma pack(push, 1)` 移到 `#include "HRef_ID.h"` **之前** |
| `UI/drv_send_UI.h` | Linux 分支添加 `#include <stdint.h>` / `<stddef.h>` |
| `UI/drv_send_UI.c` | Linux 分支 include 适配层，移除重复的 stub 函数 |

## 构建方法

```bash
mkdir build && cd build
cmake ../platform
make -j$(nproc)

# 生成 compile_commands.json（供 IDE 使用）
cmake ../platform -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
ln -sf build/compile_commands.json .
```

产出：
- `librefsystem.a` — 静态库
- `refsystem_test` — 测试程序

## 使用方法

```c
#include "mod_RefSystem.h"
#include <stdio.h>
#include <unistd.h>

// 1. 定义回调函数
static void on_game_robot_status(void *data)
{
    ext_game_robot_status_t *status = (ext_game_robot_status_t *)data;
    printf("robot_id=%d, HP=%d\n", status->robot_id, status->remain_HP);
}

static void on_power_heat(void *data)
{
    ext_power_heat_data_t *heat = (ext_power_heat_data_t *)data;
    printf("chassis_power_buffer=%d\n", heat->chassis_power_buffer);
}

int main(int argc, char *argv[])
{
    // 2. 配置串口（必须在 RefSystem_Init 之前调用）
    Ref_System_SetSerial("/dev/ttyUSB0", 115200);

    // 3. 注册回调（与 ARM 平台 API 完全一致）
    Attach_Ref_rec_callback(Index_game_robot_status, on_game_robot_status);
    Attach_Ref_rec_callback(Index_power_heat_data, on_power_heat);

    // 4. 初始化（会打开串口、启动 RX 线程）
    //    注意：RefSystem_Init 内部会死等 game_robot_status (0x0201) 包
    //    如果裁判系统未发送该包，程序会一直阻塞
    RefSystem_Init();

    // 5. 主循环
    while (1) {
        // 查询数据有效性（超时时间单位 ms）
        if (IsRefDataValid(Index_power_heat_data, 10000))
            printf("ONLINE\n");
        sleep(1);
    }
    return 0;
}
```

## 关键注意事项

### 1. struct 对齐（最重要）

裁判系统协议是二进制协议，所有结构体必须 1 字节对齐。原库在 ARM 上用 `__packed` 属性，Linux 上必须用 `#pragma pack(push, 1)`。

**关键**：`#pragma pack(push, 1)` 必须在 `#include "HRef_ID.h"` **之前**生效，否则 `FrameHeader_t` 会因对齐填充变成 6 字节（正确应为 5 字节），导致协议解析全部失败。

在 `drv_RefReceive.h` 中的正确顺序：
```c
#elif defined __linux__
#include <stdint.h>
// ... 其他 include ...

#pragma pack(push, 1)    // ← 必须在 HRef_ID.h 之前
#define __packed
#endif

#include "HRef_ID.h"      // ← 此时所有结构体都会被 pack
```

### 2. RefSystem_Init 阻塞问题

`RefSystem_Init()` 内部会死等 `game_robot_status`（CmdID 0x0201）包来获取 `self_id`。如果裁判系统不发送该包（比赛未开始、机器人未注册等），程序会永远阻塞。

解决方案：绕过 `RefSystem_Init()`，直接调用 `Ref_Data_Receive_Init()`：
```c
Ref_System_SetSerial("/dev/ttyUSB0", 115200);
Ref_Data_Receive_Init();  // 只打开串口，不等待 self_id
```

### 3. 串口配置

- `Ref_System_SetSerial(dev_name, baud_rate)` 必须在初始化之前调用
- 默认波特率 115200，设备名 `/dev/ttyUSB0`
- 支持的波特率：9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600
- 串口配置为 8N1（8 数据位、无校验、1 停止位）、原始模式

### 4. 线程模型

| RT-Thread API | POSIX 实现 |
|---------------|-----------|
| `rt_thread_create` | `pthread_create` (detached) |
| `rt_thread_delay` / `rt_thread_mdelay` | `usleep` |
| `rt_sem_create/take/release` | `sem_init/sem_wait/sem_post` |
| `rt_mutex_create/take/release` | `pthread_mutex` (recursive) |
| `rt_timer_init/start` | 独立线程 + `usleep` 循环 |
| `rt_device_find` | `open()` + `termios` 配置 |
| `rt_device_write` | `write()` + 触发 `tx_complete` 回调 |

### 5. RX 数据流

```
串口硬件 → read() → DJI_ProtocolParse() → RecRefData() → RefDataProcess() → 用户回调
                    （协议解析 + CRC 校验）                （分发到注册的回调）
```

RX 线程在 `rt_device_find()` 时自动创建，持续读取串口数据并喂给协议解析器。

### 6. 可选模块

CMakeLists.txt 中默认注释了 Decision 模块，需要时取消注释并添加宏定义：
```cmake
# 取消注释 Decision 源文件，并添加对应宏：
add_definitions(-DREF_SENTRY_DECISION)   # 哨兵决策
# 或
add_definitions(-DREF_RADAR_DECISION)    # 雷达决策
```

类似地，可通过宏开启其他模块：
- `REF_USE_UI` — UI 绘制
- `REF_USE_ROBOTS_COMMUNICATE` — 机器人间通信
- `REF_USE_CUSTOM` — 自定义数据

## 适配层 API 一览

```c
// 用户接口（必须在 Init 前调用）
void Ref_System_SetSerial(const char *dev_name, int baud_rate);

// RT-Thread 兼容 API（库内部使用，用户一般不需要直接调用）
rt_tick_t    rt_tick_get(void);
rt_thread_t  rt_thread_create(...);
rt_err_t     rt_thread_startup(rt_thread_t);
rt_err_t     rt_thread_delay(rt_tick_t);
rt_err_t     rt_thread_mdelay(rt_uint32_t);
rt_sem_t     rt_sem_create(...);
rt_err_t     rt_sem_init(...);
rt_err_t     rt_sem_take(rt_sem_t, rt_int32_t);
rt_err_t     rt_sem_release(rt_sem_t);
rt_mutex_t   rt_mutex_create(...);
rt_err_t     rt_mutex_take(rt_mutex_t, rt_int32_t);
rt_err_t     rt_mutex_release(rt_mutex_t);
rt_err_t     rt_timer_init(...);
rt_err_t     rt_timer_start(struct rt_timer *);
rt_device_t  rt_device_find(const char *);
rt_size_t    rt_device_write(rt_device_t, rt_uint32_t, const void *, rt_size_t);
rt_err_t     rt_device_set_tx_complete(...);
rt_err_t     rt_device_set_rx_indicate(...);
rt_err_t     Ref_Data_Receive_Init(void);
```
