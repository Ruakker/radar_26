# RefSystem 裁判系统模块使用说明文档

## 1. 模块概述

RefSystem 是 RoboMaster 2026 赛季裁判系统通信模块，运行于 RT-Thread (RTT) 实时操作系统之上，通过 UART 串口与裁判系统进行数据交互。支持数据接收解析、UI 绘制、多机器人通信、哨兵/雷达自主决策和自定义消息等功能。

**作者**: ytie
**协议版本**: RoboMaster 2026 通信协议 V1.3.0

---

## 2. 目录结构

```
RefSystem/
├── mod_RefSystem.c/h          # 顶层统一初始化入口
├── Kconfig                    # RT-Thread 菜单配置
├── SConscript                 # SCons 构建脚本
├── RefDrv/                    # 核心裁判系统驱动
│   ├── HRef_ID.h              # 协议结构体、命令码、机器人ID定义
│   ├── drv_RefReceive.c/h     # 串口接收解析
│   ├── drv_RefSend.c/h        # 串口发送控制
│   └── drv_CRC.c/h            # CRC8/CRC16 校验
├── UI/                        # 操作手客户端UI绘制
│   ├── drv_draw_UI.c/h        # UI绘制中间层
│   └── drv_send_UI.c/h        # UI发送底层
├── Communicate/               # 多机器人通信
│   └── drv_Communicate.c/h
├── Decision/                  # 哨兵/雷达自主决策
│   └── drv_Decision_cmd.c/h
└── Custom/                    # 自定义消息 (0x0308)
    ├── drv_Custom.c/h
    └── drv_utf.c/h            # UTF-8 → UTF-16 转换
```

---

## 3. 配置与编译

### 3.1 Kconfig 配置项

通过 RT-Thread 的 menuconfig 进行配置：

| 配置项 | 说明 | 默认值 |
|--------|------|--------|
| `BSP_USING_REF_V2` | 顶层启用开关 | n |
| `REF_USE_ROBOTS_COMMUNICATE` | 多机器人通信功能 | n |
| `REF_USE_CUSTOM` | 自定义消息 0x0308 | n |
| `REF_USE_UI` | 操作手 UI 绘制（三选一） | y |
| `REF_SENTRY_DECISION` | 哨兵自主决策（三选一） | n |
| `REF_RADAR_DECISION` | 雷达自主决策（三选一） | n |
| `REF_SENTRY_PATH_DISPLAY` | 哨兵路径显示（依赖哨兵决策） | n |
| `REF_RADAR_COORDINATE_SEND` | 雷达坐标发送（依赖雷达决策） | y |
| `BSP_REF_USART_NAME` | UART 设备名称 | uart2 |
| `BSP_REF_USART_BUND` | 波特率 | 115200 |
| `REF_THREAD_STACK_DJI` | 线程栈大小 | 2048 |
| `REF_THREAD_PRIO_DJI` | 线程优先级 | 7 |
| `REF_THREAD_TICK_DJI` | 线程时间片 | 10 |

> **注意**: `REF_USE_UI`、`REF_SENTRY_DECISION`、`REF_RADAR_DECISION` 为三选一，分别对应不同机器人类别。各机器人类型对应的配置：
> - 步兵/英雄/工程/飞镖/无人机 → `REF_USE_UI`
> - 哨兵 → `REF_SENTRY_DECISION`
> - 雷达 → `REF_RADAR_DECISION`

### 3.2 编译

使用 SCons 构建系统，`SConscript` 会根据 Kconfig 配置自动选择编译的子目录。不满足依赖的源文件不会被编译。

---

## 4. 核心驱动层 (RefDrv)

### 4.1 前置要求 —— 必须先注册再初始化 {#prerequisites}

> **重要**: 在调用 `RefSystem_Init()` 之前，**必须**完成所有回调函数和操作函数的注册。`RefSystem_Init()` 内部会立即创建线程并开始收发数据，初始化完成后再注册将导致回调未生效或线程访问空指针。

根据启用的功能模块，按需调用以下接口：

| 使用场景 | 调用的注册接口 | 所属头文件 |
|----------|-------------------|-----------|
| 接收裁判系统数据（可选） | `Attach_Ref_rec_callback(CmdIDIndex_e, RefData_CallBack_ptr)` | [drv_RefReceive.h](RefDrv/drv_RefReceive.h) |
| 使用 UI | `UI_Set_Operation(RefData_UI_ptr init, RefData_UI_ptr update)` | [drv_send_UI.h](UI/drv_send_UI.h) |
| 哨兵/雷达决策 | `Decision_Set_Operation(RefData_Decision_ptr decision, RefData_Addition_ptr addition)` | [drv_Decision_cmd.h](Decision/drv_Decision_cmd.h) |
| 多机通信接收（可选） | `Attach_Com_rec_callback(Com_ID_e, ComData_CallBack_ptr)` | [drv_RefReceive.h](RefDrv/drv_RefReceive.h) |

**各接口详细说明**：

#### `Attach_Ref_rec_callback()` — 裁判系统数据接收回调

```c
#include "drv_RefReceive.h"
void Attach_Ref_rec_callback(CmdIDIndex_e CmdIDIndex, RefData_CallBack_ptr callback);
```

| 参数 | 说明 |
|------|------|
| `CmdIDIndex` | 要监听的数据索引，取值见 [4.3 节](#receive-callback-table) |
| `callback` | `void (*)(void *data)` 类型的回调函数，收到数据时被调用 |

#### `UI_Set_Operation()` — UI 初始化/更新函数

```c
#include "drv_send_UI.h"
void UI_Set_Operation(RefData_UI_ptr init, RefData_UI_ptr update);
```

| 参数 | 说明 |
|------|------|
| `init` | `void (*)(void)` UI 注册函数，在其中调用 `Attach_UI_Object()` 注册所有 UI 元素 |
| `update` | `void (*)(void)` UI 数据更新函数，每 25Hz 调用一次，在其中从云台获取数据并处理触发式显示 |

> `init` 或 `update` 任一为 `NULL` 将导致 `UI_Init()` 返回 `RT_ERROR`。

#### `Decision_Set_Operation()` — 自主决策更新函数

```c
#include "drv_Decision_cmd.h"
void Decision_Set_Operation(RefData_Decision_ptr decision_update, RefData_Addition_ptr addition_update);
```

| 参数 | 说明 |
|------|------|
| `decision_update` | 返回决策指令结构体（哨兵返回 `sentry_cmd_info_t`，雷达返回 `radar_cmd_info_t`），每 20Hz 调用 |
| `addition_update` | 返回附加数据结构体（哨兵路径/雷达坐标），条件编译启用时按对应频率调用 |

> `decision_update` 为 `NULL` 将导致 `Decision_Data_Send_Init()` 返回 `RT_ERROR`。若启用了路径/坐标发送，`addition_update` 也不能为 `NULL`。

#### `Attach_Com_rec_callback()` — 多机通信数据接收回调

```c
#include "drv_RefReceive.h"
void Attach_Com_rec_callback(Com_ID_e com_id, ComData_CallBack_ptr callback);
```

| 参数 | 说明 |
|------|------|
| `com_id` | 通信子 ID，见 `Com_ID_e` 枚举（如 `Com_ID_opponent_position`） |
| `callback` | `void (*)(void *data, Ref_Robot_e sender)` 类型的回调，`sender` 为发送者角色 |

#### `Ref_Mult_Comunicate()` — 多机通信发送

```c
#include "drv_Communicate.h"
rt_err_t Ref_Mult_Comunicate(Ref_Robot_e rec_robot, Com_ID_e com_id, uint8_t *send_data_p, uint8_t size);
```

| 参数 | 说明 |
|------|------|
| `rec_robot` | 接收者角色（`REF_HERO`/`REF_SENTRY` 等） |
| `com_id` | 通信子 ID |
| `send_data_p` | 数据指针 |
| `size` | 数据大小，必须等于 `GET_COM_LENGTH(com_id)` |

#### `Custom_Message_Send()` / `Custom_Info_Send()` — 自定义消息

```c
#include "drv_Custom.h"
rt_err_t Custom_Message_Send(const char *str);        // 发送任意 UTF-8 字符串
rt_err_t Custom_Info_Send(Custom_Info_Index_t info);  // 发送预定义消息索引
```

---

### 4.2 初始化

```c
#include "mod_RefSystem.h"

// 1. 先注册所有回调（见上节）
// 2. 再调用初始化
rt_err_t err = RefSystem_Init();
if (err != RT_EOK) {
    // 处理初始化失败
}
```

**正确的调用顺序**：

```
① Attach_Ref_rec_callback()    ← 注册裁判系统数据回调
② UI_Set_Operation()            ← 注册 UI 初始化/更新函数（若使用 UI）
③ Decision_Set_Operation()      ← 注册决策更新函数（若使用哨兵/雷达）
④ Attach_Com_rec_callback()     ← 注册多机通信回调（若使用通信）
⑤ RefSystem_Init()              ← 最后调用，启动所有线程
```

`RefSystem_Init()` 内部初始化流程（按顺序）：
1. `Ref_Data_Receive_Init()` — 初始化 UART 接收（必须）
2. `UI_Init()` — 初始化 UI，调用 `UI_Set_Operation` 注册的 `init` 函数（条件编译）
3. `Decision_Data_Send_Init()` — 初始化决策（条件编译）
4. `Communicate_Data_Send_Init()` — 初始化多机通信（条件编译）
5. `Custom_Data_Send_Init()` — 初始化自定义消息（条件编译）

### 4.3 接收数据 — 注册回调 {#receive-callback-table}

裁判系统会通过 UART 持续下发各类型数据（比赛状态、机器人血量、位置、功率热量等）。通过注册回调函数来获取这些数据：

```c
#include "drv_RefReceive.h"

// 定义回调函数
void on_game_state(void *data) {
    ext_game_state_t *state = (ext_game_state_t *)data;
    // 处理比赛状态数据
}

void on_robot_pos(void *data) {
    ext_game_robot_pos_t *pos = (ext_game_robot_pos_t *)data;
    // x = pos->x, y = pos->y, yaw = pos->yaw
}

// 在 RefSystem_Init() 之前注册
Attach_Ref_rec_callback(Index_game_state, on_game_state);
Attach_Ref_rec_callback(Index_game_robot_pos, on_robot_pos);
```

**全部可注册的回调索引**（定义在 `CmdIDIndex_e` 枚举中）：

| 索引 | 命令码 | 说明 |
|------|--------|------|
| `Index_game_state` | 0x0001 | 比赛状态（阶段+剩余时间） |
| `Index_game_result` | 0x0002 | 比赛结果 |
| `Index_game_robot_survivors` | 0x0003 | 全场机器人血量 |
| `Index_event_data` | 0x0101 | 场地事件 |
| `Index_referee_warning` | 0x0104 | 裁判警告 |
| `Index_dart_info` | 0x0105 | 飞镖信息 |
| `Index_game_robot_status` | 0x0201 | 本机机器人状态（含ID） |
| `Index_power_heat_data` | 0x0202 | 功率热量数据 |
| `Index_game_robot_pos` | 0x0203 | 本机位置坐标 |
| `Index_buff_musk` | 0x0204 | 增益数据 |
| `Index_robot_hurt` | 0x0206 | 伤害状态 |
| `Index_shoot_data` | 0x0207 | 射击数据 |
| `Index_bullet_remaining` | 0x0208 | 剩余弹量 |
| `Index_rfid_status` | 0x0209 | RFID 状态 |
| `Index_dart_client_cmd` | 0x020A | 飞镖客户端指令 |
| `Index_land_robot_location_info` | 0x020B | 地面机器人位置 |
| `Index_radar_mark_data_t` | 0x020C | 雷达标记进度 |
| `Index_sentry_info` | 0x020D | 哨兵决策数据 |
| `Index_radar_info_t` | 0x020E | 雷达决策数据 |
| `Index_student_interactive_data` | 0x0301 | 机器人间交互数据 |
| `Index_robot_command_map` | 0x0303 | 客户端小地图 |
| `Index_opponent_position_t` | 0x0A01 | 对方位置（雷达链路） |
| `Index_opponent_health_t` | 0x0A02 | 对方血量（雷达链路） |
| `Index_opponent_ammo_t` | 0x0A03 | 对方弹药（雷达链路） |
| `Index_opponent_team_status_t` | 0x0A04 | 对方占领状态（雷达链路） |
| `Index_opponent_buffs_t` | 0x0A05 | 对方增益（雷达链路） |
| `Index_opponent_key_t` | 0x0A06 | 对方密钥（雷达链路） |

### 4.3 获取数据 — getRefData

如果要读取已缓存的数据而不通过回调，可使用 `getRefData()`：

```c
// 获取本机位置
ext_game_robot_pos_t pos;
getRefData(&pos, sizeof(pos),
           offset_of(DJI_Data_t, ext_game_robot_pos),  // 外层偏移
           0, 0, 0);                                    // 内层偏移, bit_start, bit_num

// 获取血量（位域提取示例）
uint16_t hp;
getRefData(&hp, sizeof(hp),
           offset_of(DJI_Data_t, ext_game_robot_status),
           offset_of(ext_game_robot_status_t, remain_HP),
           0, 0);
```

提供了三个宏简化调用：
- `structGet_pram(dst, Struct)` — 获取整个结构体
- `memberGet_parm(dst, Struct, member)` — 获取结构体成员
- `bitGet_parm(dst, Struct, member, bit_start, bit_num)` — 获取位域

### 4.4 判断数据有效性

```c
// 判断某个数据是否在指定时间内更新过
if (IsRefDataValid(Index_game_robot_status, 500)) {  // 500ms 内有效
    // 数据有效
}

// 判断裁判系统整体是否在线（10秒内有数据即为在线）
if (ISRefValid()) {
    // 裁判系统在线
}
```

### 4.5 本机 ID 信息

接收 0x0201（机器人状态）时会自动解析并填充 `ref_IdData`：

```c
extern Ref_id_t ref_IdData;

// ref_IdData 结构体包含：
//   self_id    — 本机机器人ID（如 3 = 红方3号步兵）
//   client_id  — 对应客户端ID（如 0x0103 = 红方步兵3号客户端）
//   team_color — 己方颜色（RED_TEAM / BLUE_TEAM）
//   robot_id[] — 己方所有机器人ID数组（按 Ref_Robot_e 索引）
```

**机器人 ID 对照表**：

| 红方 ID | 蓝方 ID | 角色 |
|---------|---------|------|
| 1 | 101 | 英雄 |
| 2 | 102 | 工程 |
| 3 | 103 | 步兵3号 |
| 4 | 104 | 步兵4号 |
| 5 | 105 | 步兵5号 |
| 6 | 106 | 无人机 |
| 7 | 107 | 哨兵 |
| 8 | 108 | 飞镖 |
| 9 | 109 | 雷达 |

---

## 5. UI 模块

UI 模块用于在操作手客户端屏幕上绘制图形、文字，辅助操作手了解机器人状态。

### 5.1 架构

```
用户层 (app_UI.c)          注册 UI 对象 + 更新数据
    ↓
中间层 (drv_draw_UI.c)     设置图形属性 / 触发式显示控制
    ↓
底层 (drv_send_UI.c)       拼包（≤7个图形/包）+ 25Hz 定时发送
```

### 5.2 注册 UI 对象

```c
#include "drv_draw_UI.h"

// 1. 定义回调函数 — 在每次发送前被调用，用于更新图形属性
void my_line_callback(UI_Object *obj) {
    UI_Set_Line(obj, UiGreen, 3, Ui_layer_0, 100, 200, 500, 600);
}

void my_float_callback(UI_Object *obj) {
    UI_Set_Float(obj, UiCyan, 2, Ui_layer_1, 800, 400, 16, current_heat);
}

// 2. 在初始化函数中注册
void app_UI_init(void) {
    // 注册图形元素
    Attach_UI_Object(UiLine, UiGreen, TRANS_FOREVER, 5, my_line_callback);
    // 注册浮点数 — 每5个周期发送一次
    Attach_UI_Object(UiFloat, UiCyan, TRANS_FOREVER, 5, my_float_callback);
    // 注册字符串
    Attach_UI_Object(UiStr, UiWhite, TRANS_FOREVER, 10, my_string_callback);
    // 注册触发式发送（只在状态变化时发送）
    Attach_UI_Object(UiRect, UiRed, TRANS_NULL, 0, stuck_alert_callback);
}

// 3. 设置 UI 操作函数
UI_Set_Operation(app_UI_init, app_UI_update);
```

**Attach_UI_Object 参数说明**：
| 参数 | 说明 |
|------|------|
| `object_type` | 图形类型：`UiLine`/`UiRect`/`UiCircle`/`UiEllipse`/`UiArc`/`UiFloat`/`UiInt`/`UiStr` |
| `color` | 颜色：`UiTeam`/`UiYellow`/`UiGreen`/`UiOrange`/`UiMagenta`/`UiPink`/`UiCyan`/`UiBlack`/`UiWhite` |
| `TransType` | `TRANS_FOREVER`(-1)永久发送 / `TRANS_NULL`(0)触发式 / `N`固定N次 |
| `send_period` | 发送周期间隔（每N次轮询发送1次，0表示每次轮询都发） |
| `fun` | 回调函数指针 |

### 5.3 UI 图形设置函数

```c
// 直线：起点(x1,y1) → 终点(x2,y2)
UI_Set_Line(obj, color, width, layer, x1, y1, x2, y2);

// 矩形：对角顶点
UI_Set_Rect(obj, color, width, layer, x1, y1, x2, y2);

// 正圆：圆心(x,y) + 半径
UI_Set_Circle(obj, color, width, layer, x, y, radius);

// 椭圆：圆心(x,y) + x半轴 + y半轴
UI_Set_Ellipse(obj, color, width, layer, x, y, xSemi, ySemi);

// 圆弧：圆心(x,y) + x半轴 + y半轴 + 起止角度
UI_Set_Arc(obj, color, width, layer, x, y, xSemi, ySemi, startAngle, endAngle);

// 浮点数：value × 1000 后显示
UI_Set_Float(obj, color, width, layer, x, y, fontSize, value);

// 整数
UI_Set_Int(obj, color, width, layer, x, y, fontSize, value);

// 字符串：最大30字节
UI_Set_String(obj, color, width, layer, x, y, fontSize, str, str_len);

// 单独修改颜色/线宽
UI_Set_Color(obj, color);
UI_Set_Width(obj, width);
```

### 5.4 触发式显示控制

用于需要在特定条件才显示的元素（如卡弹警告、自瞄状态）：

```c
// 在数据更新函数中
void app_UI_update(void) {
    static uint8_t last_stuck = 0;

    // 检查堵弹状态变化，变化时触发UI创建/删除
    UI_Checkout_Object_Change(
        current_stuck,    // 当前值
        last_stuck,       // 上次值
        1,                // 显示条件（当前值==此值时显示）
        stuck_callback    // 元素回调
    );
    last_stuck = current_stuck;
}
```

### 5.5 UI 复位

```c
UI_Reset_All();  // 删除所有图层 + 下次运行重新绘制全部元素
```

### 5.6 线程参数

- 刷新频率：25Hz（`UI_REFRESH_RATE=25`）
- 图形打包：每包最多 7 个图形元素
- 字符串：单个字符串独立打包（固定 30 字节数据段）

---

## 6. 哨兵/雷达自主决策模块 (Decision)

### 6.1 哨兵决策 (REF_SENTRY_DECISION)

```c
#include "drv_Decision_cmd.h"

// 1. 定义决策数据更新函数
sentry_cmd_info_t get_sentry_cmd(void) {
    sentry_cmd_info_t cmd = {0};
    cmd.confirm_revive = 1;              // 确认复活
    cmd.exchange_ammo_amount = 100;      // 兑换发弹量
    cmd.sentry_status = 0;               // 哨兵姿态
    cmd.energy_mechanism_activate = 0;   // 是否激活能量机关
    return cmd;
}

// 2. 可选：哨兵路径显示
sentry_path_data_t get_sentry_path(void) {
    sentry_path_data_t path = {0};
    // 填充路径数据...
    return path;
}

// 3. 注册函数指针（在 RefSystem_Init() 之前）
Decision_Set_Operation(get_sentry_cmd, get_sentry_path);
```

发送频率：
- 哨兵决策指令 (0x0120)：20Hz
- 哨兵路径显示 (0x0305)：1Hz

### 6.2 雷达决策 (REF_RADAR_DECISION)

```c
// 1. 定义决策数据更新函数
radar_cmd_info_t get_radar_cmd(void) {
    radar_cmd_info_t cmd = {0};
    cmd.radar_cmd = 1;       // 请求触发双倍易伤
    cmd.password_cmd = 1;    // 更新加密密钥
    // 设置密钥值...
    return cmd;
}

// 2. 可选：雷达坐标发送
radar_map_robot_data_t get_radar_coord(void) {
    radar_map_robot_data_t data = {0};
    // 填充对方和我方机器人坐标...
    return data;
}

// 3. 注册函数指针
Decision_Set_Operation(get_radar_cmd, get_radar_coord);
```

发送频率：
- 雷达决策指令 (0x0121)：20Hz
- 雷达坐标发送 (0x0307)：5Hz

---

## 7. 多机器人通信模块 (Communicate)

用于己方机器人之间互相传递数据（如共享对方位置信息）。

### 7.1 发送数据

```c
#include "drv_Communicate.h"

// 发送对方位置信息给哨兵
com_opponent_position_t pos = {
    .opponent_hero_position_x = 1234,
    .opponent_hero_position_y = 5678,
    // ... 填充其他机器人坐标
};

Ref_Mult_Comunicate(REF_SENTRY,           // 接收者
                    Com_ID_opponent_position, // 通信 ID
                    (uint8_t *)&pos,
                    sizeof(pos));
```

### 7.2 接收数据

```c
// 注册回调
void on_opponent_position(void *data, Ref_Robot_e sender) {
    com_opponent_position_t *pos = (com_opponent_position_t *)data;
    // sender 为发送者角色（ID_TO_ROBOT 转换后的值）
}

Attach_Com_rec_callback(Com_ID_opponent_position, on_opponent_position);
```

### 7.3 通信机制

- 每台机器人维护独立的发送缓冲区
- 同类型数据（相同 com_id）在缓冲区中只会保留最新值
- 缓冲区满后调用返回 `RT_ERROR`
- 发送频率：20Hz，轮询各机器人缓冲区

### 7.4 添加自定义通信 ID

1. 在 [HRef_ID.h](RefDrv/HRef_ID.h) 的 `Com_ID_e` 枚举中添加新 ID（在 `Com_ID_NUM` 之前）
2. 定义对应的数据结构体
3. 在 `get_com_length[]` 数组中添加对应长度
4. 在 [drv_RefReceive.c](RefDrv/drv_RefReceive.c) 的 `RecComData()` 的 switch 中添加解析分支
5. 在 `Com_Data_t` 结构体中添加对应字段

---

## 8. 自定义消息模块 (Custom)

用于向己方选手端对话框发送自定义文本消息 (0x0308)。

### 8.1 发送自定义字符串

```c
#include "drv_Custom.h"

// 直接发送 UTF-8 字符串（内部自动转 UTF-16）
Custom_Message_Send("Hello from robot!");
```

- 字符串最大长度：15 个 Unicode 字符（30 字节 UTF-16）
- 发送频率：3Hz
- 环形缓冲区容量：20 条消息

### 8.2 发送预定义消息

先在 [drv_Custom.h](Custom/drv_Custom.h) 中添加消息定义：

```c
// 在 Custom_Info_Index_t 枚举中添加索引（在 CUSTOM_MSG_COUNT 之前）
typedef enum {
    CUSTOM_MSG_GIMBAL_OFF = 0,
    CUSTOM_MSG_REFEREE_OFF,
    CUSTOM_MSG_CHASSIS_OFF,
    CUSTOM_MSG_YOUR_NEW_MSG,   // 新增
    CUSTOM_MSG_COUNT,
} Custom_Info_Index_t;

// 在 msg_string[] 中添加对应 UTF-8 字符串
static const char *const msg_string[CUSTOM_MSG_COUNT] = {
    [CUSTOM_MSG_GIMBAL_OFF]  = "Gimbal off",
    [CUSTOM_MSG_REFEREE_OFF] = "Referee off",
    [CUSTOM_MSG_CHASSIS_OFF] = "Chassis off",
    [CUSTOM_MSG_YOUR_NEW_MSG] = "Your message",  // 新增
};
```

发送：

```c
Custom_Info_Send(CUSTOM_MSG_YOUR_NEW_MSG);
```

---

## 9. 完整使用示例（AI写的仅参考，实际使用时请根据实际情况调整）

### 9.1 步兵/英雄/工程机器人

```c
#include "mod_RefSystem.h"

// === 接收回调 ===
static void on_game_robot_status(void *data) {
    ext_game_robot_status_t *status = (ext_game_robot_status_t *)data;
    // 处理机器人状态变化
}

static void on_power_heat(void *data) {
    ext_power_heat_data_t *heat = (ext_power_heat_data_t *)data;
    // 处理功率热量数据
}

// === UI 回调 ===
static void heat_ui_callback(UI_Object *obj) {
    ext_power_heat_data_t heat;
    getRefData(&heat, sizeof(heat),
               offset_of(DJI_Data_t, ext_power_heat_data), 0, 0, 0);
    UI_Set_Float(obj, UiCyan, 2, Ui_layer_0, 800, 400, 16,
                 heat.shooter_id1_17mm_cooling_heat);
}

// === UI 初始化 ===
static void app_UI_init(void) {
    Attach_UI_Object(UiFloat, UiCyan, TRANS_FOREVER, 2, heat_ui_callback);
    // ... 注册更多UI元素
}

// === UI 数据更新 ===
static void app_UI_update(void) {
    // 从云台获取数据
    // 处理触发式发送
}

// === 入口 ===
int main(void) {
    // 1. 注册接收回调
    Attach_Ref_rec_callback(Index_game_robot_status, on_game_robot_status);
    Attach_Ref_rec_callback(Index_power_heat_data, on_power_heat);

    // 2. 设置 UI 操作函数
    UI_Set_Operation(app_UI_init, app_UI_update);

    // 3. 初始化裁判系统
    rt_err_t err = RefSystem_Init();
    if (err != RT_EOK) {
        // 错误处理
        return -1;
    }

    // 主循环
    while (1) {
        rt_thread_mdelay(10);
    }
    return 0;
}
```

### 9.2 哨兵机器人

```c
#include "mod_RefSystem.h"

static sentry_cmd_info_t get_sentry_decision(void) {
    sentry_cmd_info_t cmd = {0};
    // 哨兵决策逻辑...
    return cmd;
}

static sentry_path_data_t get_sentry_path(void) {
    sentry_path_data_t path = {0};
    // 路径规划...
    return path;
}

int main(void) {
    // 注册决策函数
    Decision_Set_Operation(get_sentry_decision, get_sentry_path);

    // 初始化
    rt_err_t err = RefSystem_Init();
    if (err != RT_EOK) {
        return -1;
    }

    while (1) {
        rt_thread_mdelay(10);
    }
    return 0;
}
```

### 9.3 雷达机器人

```c
#include "mod_RefSystem.h"

static radar_cmd_info_t get_radar_decision(void) {
    radar_cmd_info_t cmd = {0};
    // 雷达决策逻辑...
    return cmd;
}

static radar_map_robot_data_t get_radar_coordinates(void) {
    radar_map_robot_data_t data = {0};
    // 雷达探测坐标...
    return data;
}

int main(void) {
    Decision_Set_Operation(get_radar_decision, get_radar_coordinates);
    rt_err_t err = RefSystem_Init();
    // ...
}
```

---

## 10. 注意事项

1. **发送频率限制**：裁判系统要求发送频率上限为 30Hz，`ref_write()` 底层通过信号量控频（约 34ms 间隔），所有通过 0x0301 发送的数据都受此限制。

2. **ID 依赖**：裁判系统 0x0201（机器人状态）数据会触发本机 ID 自发现，在收到第一条 0x0201 之前，`ref_IdData` 中的 ID 数据为无效值。

3. **串口 DMA**：ARM 平台上必须使用 DMA 接收模式（`RT_SERIAL_USING_DMA`），中断模式会影响拼包逻辑。

4. **线程栈配置**：默认栈大小 2048 字节，如果注册的 UI 元素较多或数据量较大，可能需要增大 `REF_THREAD_STACK_DJI`。

5. **UI 元素上限**：`UI_OBJECT_NUM_MAX` 默认为 150，即最多注册 150 个图形+字符串元素。

6. **多机通信缓冲区**：每个机器人通信缓冲区最大 112 字节（`Robot_Interact_DataLen`），同一 com_id 数据在缓冲区中只保留最新值，新数据会覆盖旧数据。

7. **自定义消息**：0x0308 数据包固定发送 34 字节（协议要求），不满 30 字节的用户数据会以 0x00 填充。

8. **平台兼容**：代码支持 ARM（RT-Thread）、Linux、Windows 三平台，非 ARM 平台上的 `rt_device_write()` 需要自行实现。

9. **Linux/Windows 调试**：非 ARM 平台下直接调用 `DJI_ProtocolParse(uint8_t *data, uint16_t size)` 解析数据，无需创建线程。

---

## 11. 协议参考

完整协议文档位于 `file/` 目录：
- [RoboMaster 2026 通信协议 V1.3.0](file/RoboMaster%202026%20机甲大师高校系列赛通信协议%20V1.3.0（20260327）.pdf)

历史版本位于 `file/往期协议/` 目录。
