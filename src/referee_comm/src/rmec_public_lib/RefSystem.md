# 裁判系统模块说明
## 目录
- **开发信息**
- **模块概览**
- **使用说明**
  - 快速开始
  - 重点变量
  - 初始化
  - 功能函数
  - 拓展说明

## 开发信息
| 项目 | 说明 |
|------|------|
| **模块名称** | [裁判系统数据解析与外部读取] |
| **版本** | v1.1.2 |
| **指导规划** | [李纪晨] |
| **维护者** | [李和美] |
| **维护者联系方式** | qq:1870594308 |
| **最后更新** | 2026-1-10 |

### 功能描述
    完成裁判系统数据的接收、解析，外部对裁判系统数据的读取（包括结构体、结构体成员、成员位数据）与数据更新时间信息读取

### 版本说明
>该裁判系统模块目前是依照25.11发布的26赛季裁判系统串口协议编写的，暂不含图传、雷达、自定义控制端等非常规链路   
>**注：联盟赛出现了比赛开始后，英雄裁判系统频繁判断掉线的情况，已修改离线判断时间间隔为1000ms并扩大缓冲区，未查明是否是其他问题导致的离线情况** 

#### 变更说明
>由于是26赛季第一次发布，与前一版本差别较大，特增加说明，但基本是为了匹配新规做出的修改
 1. **ID： 0x0003** 不再发送敌方血量信息  
 2. **ID:  0x0101** 不同位标志的事件信息更改  
 3. **ID:  0x0105** 新增击中基地末端移动目标的反馈信息
 4. **ID:  0x0202** 删除关于第二个17mm发射机构相关的反馈信息
 5. **ID:  0x0204** 机器人射击热量冷却增益从倍率改为具体值（直接值，值为 x 表示热量冷却增加 x/s），机器人剩余能量反馈新增两个挡位
 6. **ID： 0x0209** 增益点增加
 7. **ID:  0x020C** 机器人易伤/特殊情况标识反馈增加
 8. **ID:  0x020D** 将哨兵是否脱战的反馈改为哨兵当前姿态的反馈，17mm可用兑换量改为己方能量机关是否正在激活
 9. **ID:  0x020E** 新增己方加密等级与是否可修改密钥的反馈
 10.  **ID： 0x0120** 新增修改哨兵当前姿态的指令与命令哨兵激活能量机关的指令
 11.  **ID： 0x0121** 新增密钥更新与验证指令
 12.  **ID： 0x0304** 删除常规链路下接收图传信息的指令

**详细原理说明、示例：**[语雀文档链接](https://hitwhlc.yuque.com/hero-rm/uqpee6/pq78og5eze0k45pa)
### 版本历史
| 版本 | 日期 | 变更说明 | 测试状态 | 匹配协议 |
|------|-----|----------|---------|---------|
|v1.0.0|2025-10-26|初始版本|已在步兵底盘验证| 25 v1.90 |
|v1.1.0|2025-11-12|加入线程初始化部分|已在步兵底盘验证| 25 v1.90 |
|v1.1.1|2025-11-30|匹配26赛季新串口协议|未验证| 26 v1.0 |
|v1.1.2|2026-1-10|将裁判系统线程配置独立，不再依赖ThreadCtrl.h文件|未验证| 26 v1.1.0 |  
|v1.1.3|2026-3-29|更新裁判系统串口协议，修改缓冲区空间与离线判断时间|未验证| 26 v1.3.0 | 

## 模块概览
### 硬件依赖
| 硬件组件 | 型号/规格 | 备注 |
|----------|-----------|------|
| 通信接口 |   UART   | BAUD_RATE_115200 |

### 软件架构
    Refsystem/
    ├── drv_                 # 底层 CRC校验
    │   ├── drv_CRC.c
    │   └── drv_CRC.h
    ├── HRef_ID.h            # 机器人/客户端ID
    ├── mode_                # 功能 解析与读取
    │   ├── mod_RefSystem.c
    │   └── mod_RefSystem.h
    └── RefSystem.md         # 模块说明文档

## 使用说明
### 快速开始
1. 使用时仅需包含`mod_RefSystem.h`，请删除关于老版裁判系统的文件包含
2. 需要更改所有读取裁判系统信息的接口函数（会有报错），具体使用方式参考下文
3. 若需要判断裁判系统是否掉线/各包的收发频率，请使用新的接口函数。新版裁判系统在这部分也沿用了老版本的同名结构体，所以可能会出现**程序不报错且运行正常的情况**，但老版这部分管理混论，推荐全部修改为新版本。（包括老版本中存在但未使用的受击标志位hurt）
4. 除了模块本身代码的更新，26赛季新的裁判系统通信协议也已出炉（已附带在文件夹中），其中部分老版本需要的数据更名或不再发送（会有报错），按照需求对照协议修改即可
### 重点变量
- `DJI_Data_t DJI_ReadData`：
  - 含义简述:存放解析后裁判系统数据的结构体
- `DJI_info_t DJI_info`:
  - 含义简述：存放裁判系统（以及各数据包）信息，包括上一次数据接收时间等
### 初始化部分
- 仅需调用DJI_Init函数即可完成线程初始化，同时可以注册数据更新后的回调函数
- **线程的栈大小、优先级、时间片可以在ThreadCtrl.h配置，不配置默认为 `2048 7 10`**
#### 初始化函数样例
``` c
rt_err_t Ref_Init(void)
{
    rt_err_t res;
    /*裁判系统线程初始化*/
    res = DJI_Init();

    /*注册裁判系统数据更新后的回调函数*/
    Attach_Ref_rec_callback(Index_game_robot_survivors,Ref_Bulid_If_Hurt);
    Attach_Ref_rec_callback(Index_game_robot_state,Ref_Robot_ID);
    Attach_Ref_rec_callback(Index_robot_hurt,Ref_Robot_Set_Hurt);
    return res;
}
```
### 功能函数
- **注意所有提及的索引均指`CmdIDIndex_e`中的枚举**
#### 注册回调函数
- 理论上可以在任何地方注册或更改，但建议在初始化时调用注册，填入索引和回调函数即可
```c
/**
 * @brief 注册裁判系统数据更新的回调函数
 * 
 * @param CmdIDIndex            对应数据的索引
 * @param RefData_CallBack_ptr  回调函数
 */
void Attach_Ref_rec_callback(CmdIDIndex_e CmdIDIndex,RefData_CallBack_ptr refdata_callback);
```
- **注意：回调函数必须是`void 函数名(void *data)`的形式，其中`data`实际为对应数据存储的结构体，在函数内部完成类型转换后即可正常使用更新的数据**
- **回调函数样例：**
```c
/**
 * @brief    判断当前建筑(前哨站，哨兵，基地)是否掉血，并刷新掉血数据
 * @param    None
 * @return   None
 */
void Ref_Bulid_If_Hurt_Callback(void *data)
{
    ext_game_robot_survivors_t *robot_survivors_temp = (ext_game_robot_survivors_t *)data;
    if (Ref_Team_Color() == RED_TEAM)
    {
        hurt.isValid = 1;
        if(robot_survivors_temp->red_1_robot_HP ......)
        ......
    }
    else if ......
}
```
#### 获取裁判系统数据
- 实际调用时有以下三种模式：
  - 读取完整结构体：  
  `getRefData(structGet_pram(data,power));`读取power结构体,赋值到data   
  - 读取结构体下的成员：  
  `getRefData(memberGet_parm(data,power,power_data));`读取power结构体内成员power_data,赋值到data  
  - 读取成员的某一位或某几位：  
  `getRefData(bitGet_parm(data,power,power_data,2,3));`读取power_data第2位开始的3位数据(即2~4位),赋值到data  
- **注意：**  
    **1. 目标地址data的类型必须与要读取的数据类型完全一致，如不然，请不要用宏定义传参，并正确使用sizeof，使其为要读取的数据大小**  
    **2. 位从0开始，即一个八位数据的位范围为0~7**  
    **3. 只读一位数据，最后一个参数请填‘1’而非‘0’**   

- 其中，data均为目标数据存储变量（读出的数据存在data中），之后通过不同的宏定义传递参数以选择模式
- 以下是实际的参数显示，不需要的参数会由宏定义补零：
```c
/**
 * @brief 获取裁判系统中的数据
 * 
 * @param ptr 存储目的地址
 * @param data_size 数据大小
 * @param outer_offset 外层数据位移增量
 * @param inner_offset 内层数据位移增量
 * @param bit_start    起始位
 * @param bit_num      需要几位
 */
void getRefData(void* ptr, size_t data_size, unsigned int outer_offset, unsigned int inner_offset,uint8_t bit_start,uint8_t bit_num);
```
- **特例：位域数据读取**  
    在裁判系统协议中，有些成员使用位域操作标定了实际占用的字节数，即其实际占用字节大小与sizeof得出的大小不同，此时应该对多个位域数据拼成的完整字节进行位读取操作来正确获取数据。`getRefData`使用的底层逻辑为`offset_of`计算位移增量找到数据地址，但`offset_of`不可直接对位域成员进行操作。为了与`getRefData`的位读取操作统一，在.h文件的定义中，位域的成员都用一层单独的struct打包，具体使用示例如下：
```c
/*.h中的定义部分*/
typedef __packed struct 
{
    uint8_t game_type : 4;      // 比赛类型
    uint8_t game_progress : 4;  // 当前比赛阶段
}game_data_t;

typedef __packed struct
{
    game_data_t game_data;
    uint16_t stage_remain_time; // 当前阶段剩余时间
    uint64_t SyncTimeStamp;     // 机器人接收到该指令的精确Unix时间，当机载端收到有效的NTP服务器授时后生效
} ext_game_state_t;

/*使用示例：读取game_type和game_progress*/
uint8_t temp;
getRefData(bitGet_parm(temp,ext_game_state,game_data,0,4));//读取game_type，把game_data看作一个成员，对此成员进行第0~3位的读取存入temp
getRefData(bitGet_parm(temp,ext_game_state,game_data,4,4));//读取game_progress，把game_data看作一个成员，对此成员进行第4~7位的读取存入temp
```

#### 获取索引对应数据上一次更新时间
```c
/**
 * @brief Get the Ref Data Refresh Tick object（获取索引对应数据上一次更新时间）
 * 
 * @param CmdIDIndex    索引
 * @return rt_tick_t    上一次数据更新时间
 */
rt_tick_t GetRefDataRefreshTick(CmdIDIndex_e CmdIDIndex);
```
####  判断裁判系统下某数据包数据是否有效
- 注意，此函数用于判断某些数据（例如事件）在此函数被调用时是否失效，  
  即判断的时间为此函数被调用时刻与数据上次更新时刻间隔
```c
/**
 * @brief 判断裁判系统下某数据包数据是否有效
 * 
 * @param CmdIDIndex 数据/事件索引
 * @param out_time   认为裁判系统数据有效的最大时间
 * @return int       裁判系统是否有效（Ref_OK = 1,Ref_ERROR = 0）
 */
uint8_t IsRefDataValid(CmdIDIndex_e CmdIDIndex,rt_tick_t out_time);
```
#### 判断裁判系统数据是否有效
- 注意，此函数用于判断裁判系统是否正常工作，即判断的时间为裁判系统最近的相邻两次更新时间间隔是否小于`DJI_OUT_TIME`
```c
/**
 * @brief 判断裁判系统数据是否有效
 * 
 * @return uint8_t （Ref_OK = 1,Ref_ERROR = 0）
 */
uint8_t ISRefValid(void)
```
### 拓展说明
>**若需对模块内容进行添补与更改，请遵循以下规则**  

**1.添改命令时，命令ID与索引、解析一一对应，缺一不可**  
**2.`DJI_ReadData`中所用的结构体类型名（例如`power_t`）必须为结构体名（`power`）加后缀`_t`的形式**  
**3.定义新的命令数据存储结构体时，要以以下形式定义**    
```c
typedef __pack struct
{

}结构体类型名;
```
**4.如有使用位域标定实际字节大小的成员，需要用结构体再套一层，哪怕这个结构体本身就只有位域的数据**
```c
typedef __packed struct
{
    uint8_t armor_id : 4;  // 当血量变化类型为装甲伤害，代表装甲 ID
    uint8_t hurt_type : 4; // 血量变化类型 6种

} ext_robot_hurt_status_t;

typedef __packed struct
{
    ext_robot_hurt_status_t ext_robot_hurt_status;
} ext_robot_hurt_t;
```
