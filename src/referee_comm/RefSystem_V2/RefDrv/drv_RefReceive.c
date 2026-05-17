/**
 * @file drv_RefReceive.c 接收解析来自裁判系统的信息，并维护自身ID数据
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-05-09
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "drv_RefReceive.h"

#if defined(__linux__)
/* rt_tick_get() is provided by platform/rtthread_posix.c */
#elif defined _WIN32
/**
 * @brief WIN32环境下获取系统运行时间（tick）
 * 
 * @return rt_tick_t 系统运行时间（tick通常指ms）
 */
static rt_tick_t rt_tick_get(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (rt_tick_t)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}
#elif defined __arm__
static struct rt_messagequeue DJI_mq;                 /* 消息队列控制块 */
static uint8_t msg_pool[1024];       /* 消息队列中用到的放置消息的内存池 存储字节大小和设备供读取串口DMA时使用*/
static uint8_t DJI_buffer[1024 + 1]; // 串口接受的原始数据 DMA

#endif
/* 对裁判系统解析后的数据存放结构体 */
DJI_Data_t DJI_ReadData;//完整数据存放结构体
Com_Data_t Com_RecData;//多机通信数据接收结构体
RefID_t refId;//裁判机记录接收ID结构体
static package_t package;//拼包相关结构体
DJI_info_t DJI_info;//裁判系统状态结构体
Ref_id_t ref_IdData;//本机ID结构体

/* 多机通信子ID回调 */
static ComData_CallBack_ptr Com_callback[Com_ID_NUM];

/**
 * @brief 注册裁判系统数据更新的回调函数
 * 
 * @param CmdIDIndex            对应数据的索引
 * @param RefData_CallBack_ptr  回调函数
 */
void Attach_Ref_rec_callback(CmdIDIndex_e CmdIDIndex,RefData_CallBack_ptr refdata_callback)
{
    DJI_info.data_pack_info[CmdIDIndex].RefData_CallBack = refdata_callback;
}

/**
 * @brief 注册多机通信子ID的回调函数
 *
 * @param com_id    Com_ID_e 子命令ID
 * @param callback  回调函数
 */
void Attach_Com_rec_callback(Com_ID_e com_id, ComData_CallBack_ptr callback)
{
    if (com_id < Com_ID_NUM)
        Com_callback[com_id] = callback;
}

/**
 * @brief Get the Ref Data Refresh Tick object（获取索引对应数据上一次更新时间）
 * 
 * @param CmdIDIndex    索引
 * @return uint32_t    上一次数据更新时间
 */
uint32_t GetRefDataRefreshTick(CmdIDIndex_e CmdIDIndex)
{
    return DJI_info.data_pack_info[CmdIDIndex].rec_time;
}


/**
 * @brief 判断裁判系统下某数据包数据是否有效
 * 
 * @param CmdIDIndex 数据/事件索引
 * @param out_time   认为裁判系统数据有效的最大时间(tick)
 * @return int       裁判系统是否有效,Ref_OK==1,Ref_ERROR==0
 */
uint8_t IsRefDataValid(CmdIDIndex_e CmdIDIndex,uint32_t out_time)
{
    if (rt_tick_get() - GetRefDataRefreshTick(CmdIDIndex) <= out_time)
        return Ref_OK;
    else    
        return Ref_ERROR;
}

/**
 * @brief 判断裁判系统数据是否有效（10s内接收过认为有效）
 * 
 * @return uint8_t 
 */
uint8_t ISRefValid(void)
{
    return DJI_info.isValid;
}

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
void getRefData(void* ptr, size_t data_size, unsigned int outer_offset, unsigned int inner_offset,uint8_t bit_start,uint8_t bit_num)
{
    void* tempt_prt;
    uint64_t tempt_data;

    tempt_prt = (char *)&DJI_ReadData + outer_offset + inner_offset;

    if (bit_num != 0)//读取到位数据
    {
        if (data_size > sizeof(tempt_data))
            data_size = sizeof(tempt_data);
        memcpy(&tempt_data,tempt_prt,data_size);
        tempt_data = (tempt_data &(((1 << bit_num) - 1) << bit_start)) >> bit_start;
        tempt_prt = &tempt_data;
    }
    
    memcpy(ptr,tempt_prt,data_size);
}

/**
 * @brief    更新ID
 * @param    数据地址
 * @return   Ref_ROBO_CLIENT_ID_e
 */
static void Ref_Robot_ID_Update(void)
{
    ext_game_robot_status_t temp = DJI_ReadData.ext_game_robot_status;
    ref_IdData.self_id = temp.robot_id;
    
    // 更新客户端ID
    switch (temp.robot_id)
    {
    case REF_ROBO_R1_HERO:
        ref_IdData.client_id = REF_CLIENT_R1_HERO;
        break;
    case REF_ROBO_R2_ENGINEER:
        ref_IdData.client_id = REF_CLIENT_R2_ENGINEER;
        break;
    case REF_ROBO_R3_STANDARD:
        ref_IdData.client_id = REF_CLIENT_R3_STANDARD;
        break;
    case REF_ROBO_R4_STANDARD:
        ref_IdData.client_id = REF_CLIENT_R4_STANDARD;
        break;
    case REF_ROBO_R5_STANDARD:
        ref_IdData.client_id = REF_CLIENT_R5_STANDARD;
        break;
    case REF_ROBO_R6_AERIAL:
    case REF_ROBO_R8_DART:
        ref_IdData.client_id = REF_CLIENT_R6_AERIAL;
        break;
    case REF_ROBO_B1_HERO:
        ref_IdData.client_id = REF_CLIENT_B1_HERO;
        break;
    case REF_ROBO_B2_ENGINEER:
        ref_IdData.client_id = REF_CLIENT_B2_ENGINEER;
        break;
    case REF_ROBO_B3_STANDARD:
        ref_IdData.client_id = REF_CLIENT_B3_STANDARD;
        break;
    case REF_ROBO_B4_STANDARD:
        ref_IdData.client_id = REF_CLIENT_B4_STANDARD;
        break;
    case REF_ROBO_B5_STANDARD:
        ref_IdData.client_id = REF_CLIENT_B5_STANDARD;
        break;
    case REF_ROBO_B6_AERIAL:
    case REF_ROBO_B8_DART:
        ref_IdData.client_id = REF_CLIENT_B6_AERIAL;
        break;
    }

    switch (temp.robot_id)
    {
    case REF_ROBO_R1_HERO:
    case REF_ROBO_R2_ENGINEER:
    case REF_ROBO_R3_STANDARD:
    case REF_ROBO_R4_STANDARD:
    case REF_ROBO_R5_STANDARD:
    case REF_ROBO_R6_AERIAL:
    case REF_ROBO_R7_SENTRY:
    case REF_ROBO_R8_DART:
    case REF_ROBO_R9_RADAR:
        ref_IdData.team_color = RED_TEAM;
        ref_IdData.robot_id[REF_HERO] = REF_ROBO_R1_HERO;
        ref_IdData.robot_id[REF_ENGINEER] = REF_ROBO_R2_ENGINEER;
        ref_IdData.robot_id[REF_STANDARD3] = REF_ROBO_R3_STANDARD;
        ref_IdData.robot_id[REF_STANDARD4] = REF_ROBO_R4_STANDARD;
        ref_IdData.robot_id[REF_STANDARD5] = REF_ROBO_R5_STANDARD;
        ref_IdData.robot_id[REF_AERIAL] = REF_ROBO_R6_AERIAL;
        ref_IdData.robot_id[REF_SENTRY] = REF_ROBO_R7_SENTRY;
        ref_IdData.robot_id[REF_DART] = REF_ROBO_R8_DART;
        ref_IdData.robot_id[REF_RADAR] = REF_ROBO_R9_RADAR;
        break;
    case REF_ROBO_B1_HERO:
    case REF_ROBO_B2_ENGINEER:
    case REF_ROBO_B3_STANDARD:
    case REF_ROBO_B4_STANDARD:
    case REF_ROBO_B5_STANDARD:
    case REF_ROBO_B6_AERIAL:
    case REF_ROBO_B7_SENTRY:
    case REF_ROBO_B8_DART:
    case REF_ROBO_B9_RADAR:
        ref_IdData.team_color = BLUE_TEAM;
        ref_IdData.robot_id[REF_HERO] = REF_ROBO_B1_HERO;
        ref_IdData.robot_id[REF_ENGINEER] = REF_ROBO_B2_ENGINEER;
        ref_IdData.robot_id[REF_STANDARD3] = REF_ROBO_B3_STANDARD;
        ref_IdData.robot_id[REF_STANDARD4] = REF_ROBO_B4_STANDARD;
        ref_IdData.robot_id[REF_STANDARD5] = REF_ROBO_B5_STANDARD;
        ref_IdData.robot_id[REF_AERIAL] = REF_ROBO_B6_AERIAL;
        ref_IdData.robot_id[REF_SENTRY] = REF_ROBO_B7_SENTRY;
        ref_IdData.robot_id[REF_DART] = REF_ROBO_B8_DART;
        ref_IdData.robot_id[REF_RADAR] = REF_ROBO_B9_RADAR;
        break;
    default:
        ref_IdData.team_color = REF_ERROR;
        break;
    }
}

/**
 * @brief 数据接收后的处理（计算包频率、调用回调函数）
 * 
 * @param data_pack_info    对应的数据包信息存储结构体
 */
static void RefDataProcess(DataPack_info_t *data_pack_info, void *data)
{
    /*计算各个包的频率*/
    uint32_t now_tick = rt_tick_get();
    data_pack_info->rec_time = now_tick;
    if ((now_tick - data_pack_info->last_time) != 0)
        data_pack_info->frame = TICK_PER_SECOND / (float)(now_tick - data_pack_info->last_time); /*单位hz*/
    data_pack_info->last_time = now_tick;

    /*调用注册的回调函数*/
    if (data_pack_info->RefData_CallBack) // 如果回调函数已注册
    {
        data_pack_info->RefData_CallBack(data); // 调用回调函数
    }
}

/**
 * @brief 解析 0x0301 机器人间通信数据的子包，按 com_id 分发到注册的回调
 *
 * @param tempData 指向一包完整的 0x0301 数据
 * @param pRecBuf  解析后的数据存放地址
 */
static void RecComData(ext_rec_user_data_t *data)
{
    if (data->dataFrameHeader.receiver_ID != ref_IdData.self_id || data->dataFrameHeader.data_cmd_id<=0x200 || data->dataFrameHeader.data_cmd_id>=0x2FF)
        return;

    uint8_t pack_num = (uint8_t)(data->dataFrameHeader.data_cmd_id - COMMUNICATE_CMD_ID);//根据ID判断子包数量
    uint8_t process_p = 0;//处理指针

    while (pack_num--)
    {
        if (process_p >= Robot_Interact_DataLen)//处理指针超出数据长度
            return;

        uint8_t com_id_now = data->userData[process_p];//获取当前子包的com_id
        switch (com_id_now)
        {
            case Com_ID_opponent_position:
                if (process_p + 1 + sizeof(com_opponent_position_t) > Robot_Interact_DataLen)//解析错误
                    return;
                memcpy(&Com_RecData.com_opponent_position, &data->userData[process_p + 1], sizeof(com_opponent_position_t));//取出数据
                process_p += 1 + sizeof(com_opponent_position_t);//移动指针
                if (Com_callback[com_id_now])//判断是否注册回调
                    Com_callback[com_id_now]((void *)&Com_RecData.com_opponent_position, ID_TO_ROBOT(data->dataFrameHeader.send_ID));//调用回调
                break;
            default:
                return;//解析错误防止死循环
        }
    }
}

/**
 * @brief 记录收到的ID
 * 
 * @param ID 
 */
static void recordRefID(uint16_t ID)
{
    uint8_t flag = 0;
    for (int i = 0; i < refIndex_all; i++)
    {
        if (refId.RefID[i] == ID)
        {
            flag = 1;
            refId.refTick[i] = rt_tick_get();
        }
    }
    if (!flag)
    {
        if (refId.IDNum < refIndex_all)
        {
            refId.RefID[refId.IDNum] = ID;
            refId.IDNum++;
        }
    }
}

/**
 * @brief 解析裁判系统的数据(校验解析->存储数据->更新频率、调用回调函数)
 * @param {Frame_t} *tempData 指向裁判系统的一包数据，起始地址为帧头
 * @param {uint16_t} PakLen 本包一整包的数据长度 包括帧头以及末尾的crc校验等
 * @param {DJI_Data_t} *pRecBuf 解析后的数据的存放地址
 */
static void RecRefData(const Frame_t *const tempData, uint16_t PakLen, DJI_Data_t *const pRecBuf)
{
    /*得到数据后正常处理*/
    if (Verify_CRC8_Check_Sum((uint8_t *)tempData, LEN_HEADER) &&
        Verify_CRC16_Check_Sum((uint8_t *)tempData, PakLen)) // 帧头CRC8校验和全包CRC16校验
    {
        DJI_info.errState = noErr; // 通过校验
        pRecBuf->FrameHeader = tempData->FrameHeader;
        pRecBuf->CmdID = tempData->CmdID;
        recordRefID(tempData->CmdID);
        switch (tempData->CmdID)
        {
        case ID_game_state: // 0x0001
            pRecBuf->ext_game_state = tempData->Data.ext_game_state;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_state],(void *)(&pRecBuf->ext_game_state));
            break;
        case ID_game_result: // 0x0002
            pRecBuf->ext_game_result = tempData->Data.ext_game_result;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_result],(void *)(&pRecBuf->ext_game_result));
            break;
        case ID_game_robot_survivors: // 0x0003
            pRecBuf->ext_game_robot_survivors = tempData->Data.ext_game_robot_survivors;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_survivors],(void *)(&pRecBuf->ext_game_robot_survivors));
            break;
        case ID_event_data: // 0x0101
            pRecBuf->ext_event_data = tempData->Data.ext_event_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_event_data],(void *)(&pRecBuf->ext_event_data));
            break;
        case ID_referee_warning: // 0x0104
            pRecBuf->ext_referee_warning = tempData->Data.ext_referee_warning;
            RefDataProcess(&DJI_info.data_pack_info[Index_referee_warning],(void *)(&pRecBuf->ext_referee_warning));
            break;
        case ID_dart_info: // 0x0105
            pRecBuf->ext_dart_info = tempData->Data.ext_dart_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_dart_info],(void *)(&pRecBuf->ext_dart_info));
            break;
        case ID_game_robot_status: // 0x0201
            pRecBuf->ext_game_robot_status = tempData->Data.ext_game_robot_status;
            Ref_Robot_ID_Update();// 更新ID
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_status],(void *)(&pRecBuf->ext_game_robot_status));
            break;
        case ID_power_heat_data: // 0x0202
            pRecBuf->ext_power_heat_data = tempData->Data.ext_power_heat_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_power_heat_data],(void *)(&pRecBuf->ext_power_heat_data));
            break;
        case ID_game_robot_pos: // 0x0203
            pRecBuf->ext_game_robot_pos = tempData->Data.ext_game_robot_pos;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_pos],(void *)(&pRecBuf->ext_game_robot_pos));
            break;
        case ID_buff_musk: // 0x0204
            pRecBuf->ext_buff_musk = tempData->Data.ext_buff_musk;
            RefDataProcess(&DJI_info.data_pack_info[Index_buff_musk],(void *)(&pRecBuf->ext_buff_musk));
            break;
        case ID_robot_hurt: // 0x0206
            pRecBuf->ext_robot_hurt = tempData->Data.ext_robot_hurt;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_hurt],(void *)(&pRecBuf->ext_robot_hurt));
            break;
        case ID_shoot_data: // 0x0207
            pRecBuf->ext_shoot_data = tempData->Data.ext_shoot_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_shoot_data],(void *)(&pRecBuf->ext_shoot_data));
            break;
        case ID_bullet_remaining: // 0x0208
            pRecBuf->ext_bullet_remaining = tempData->Data.ext_bullet_remaining;
            RefDataProcess(&DJI_info.data_pack_info[Index_bullet_remaining],(void *)(&pRecBuf->ext_bullet_remaining));
            break;
        case ID_rfid_status: // 0x0209
            pRecBuf->ext_rfid_status = tempData->Data.ext_rfid_status;
            RefDataProcess(&DJI_info.data_pack_info[Index_rfid_status],(void *)(&pRecBuf->ext_rfid_status));
            break;
        case ID_dart_client_cmd: // 0x020A
            pRecBuf->ext_dart_client_cmd = tempData->Data.ext_dart_client_cmd;
            RefDataProcess(&DJI_info.data_pack_info[Index_dart_client_cmd],(void *)(&pRecBuf->ext_dart_client_cmd));
            break;
        case ID_land_robot_location_info: // 0x020B
            pRecBuf->ext_ground_robot_position = tempData->Data.ext_ground_robot_position;
            RefDataProcess(&DJI_info.data_pack_info[Index_land_robot_location_info],(void *)(&pRecBuf->ext_ground_robot_position));
            break;
        case ID_radar_mark_data_t: // 0x020C
            pRecBuf->ext_radar_mark_data = tempData->Data.ext_radar_mark_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_radar_mark_data_t],(void *)(&pRecBuf->ext_radar_mark_data));
            break;
        case ID_sentry_info: // 0x020D
            pRecBuf->ext_sentry_info = tempData->Data.ext_sentry_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_sentry_info],(void *)(&pRecBuf->ext_sentry_info));
            break;
        case ID_radar_info_t: // 0x020E
            pRecBuf->ext_radar_info = tempData->Data.ext_radar_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_radar_info_t],(void *)(&pRecBuf->ext_radar_info));
            break;
        case ID_student_interactive_data: // 0x0301 /*机器人间通信*/
            pRecBuf->ext_rec_user_data = tempData->Data.ext_rec_user_data;
            RecComData(&pRecBuf->ext_rec_user_data);
            RefDataProcess(&DJI_info.data_pack_info[Index_student_interactive_data],(void *)(&pRecBuf->ext_rec_user_data));
            break;
        case ID_robot_command_map: // 0x303 /*小地图下发信息标识：0x0303。发送频率：触发时发送
            pRecBuf->ext_robot_command_map = tempData->Data.ext_robot_command_map;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_command_map],(void *)(&pRecBuf->ext_robot_command_map));
            break;
        case ID_opponent_position_t: // 0xA01
            pRecBuf->opponent_position = tempData->Data.opponent_position;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_position_t],(void *)(&pRecBuf->opponent_position));
            break;
        case ID_opponent_health_t: // 0xA02
            pRecBuf->opponent_health = tempData->Data.opponent_health;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_health_t],(void *)(&pRecBuf->opponent_health));
            break;
        case ID_opponent_ammo_t: // 0xA03
            pRecBuf->opponent_ammo = tempData->Data.opponent_ammo;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_ammo_t],(void *)(&pRecBuf->opponent_ammo));
            break;
        case ID_opponent_team_status_t: // 0xA04
            pRecBuf->opponent_team_status = tempData->Data.opponent_team_status;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_team_status_t],(void *)(&pRecBuf->opponent_team_status));
            break;
        case ID_opponent_buffs_t: // 0xA05
            pRecBuf->opponent_buffs = tempData->Data.opponent_buffs;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_buffs_t],(void *)(&pRecBuf->opponent_buffs));
            break;
        case ID_opponent_key_t: // 0xA06
            pRecBuf->opponent_key = tempData->Data.opponent_key;
            RefDataProcess(&DJI_info.data_pack_info[Index_opponent_key_t],(void *)(&pRecBuf->opponent_key));
            break;
        default:
            break;
        }
    }
    else
    {
        if (!package.flag)
            DJI_info.err_counts++;
        else
            DJI_info.err_counts_pac++;
    }
}

/**
 * @brief 更新裁判系统时间数据，判断裁判系统是否在线
 * 
 */
static void updateDJIinfo(void)
{
    if (rt_tick_get() - DJI_info.lastT > DJI_OUT_TIME)
        DJI_info.isValid = Ref_ERROR;
    else
        DJI_info.isValid = Ref_OK;
    DJI_info.lastT = rt_tick_get();
}

#define GetNowPackageLen(dataLen) (sizeof(FrameHeader_t) + LEN_CMDID + dataLen + LEN_TAIL)
uint16_t nowFrameLens = 0;
/**
 * @brief 解析裁判系统数据的逻辑代码
 *
 * @param SrcData 收到的源数据地址
 * @param srcSize 收到的源数据长度
 */
static void DJI_protocol(uint8_t *SrcData, uint16_t srcSize)
{
    /*指向帧头*/
    uint16_t bufSize = sizeof(DJI_ReadData);
    uint8_t *pSrcData = SrcData;
    Frame_t *tempData;
    uint16_t length = 0; /*本包纯数据的长度*/

    // volatile uint16_t lenTest = sizeof(FrameHeader_t);
    updateDJIinfo(); // 更新裁判系统数据的时间戳，判断数据是否超时

    if (package.flag) // 判断是否需要拼包
    {
        DJI_info.errState = needPakage;
        if (package.needLen >= Rec_MAX_SIZE) // 判断数据包所需长度是否超过数据包最大长度
        {
            DJI_info.errState = pakageLenErr; // 超过则判断为数据包长度错误
            return;
        }
        if (package.needLen <= srcSize) // 若拼接数据包所需长度小于等于接收到的数据长度，说明可以拼包并解析
        {
            memcpy(package.data + package.nowLen, SrcData, package.needLen); // 将数据拼接到数据包中
            tempData = (Frame_t *)package.data;                              // 得到一包数据
            /*正常处理数据*/
            RecRefData(tempData, package.nowLen + package.needLen, &DJI_ReadData);
            package.flag = 0;
            /*指向下一数据头*/
            pSrcData += package.needLen;
        }
        else
        { /*考虑多次拼包需要*/
            memcpy(package.data + package.nowLen, SrcData, srcSize);
            package.nowLen += srcSize;
            package.needLen -= srcSize;
            package.flag = 1;
            return;
        }
    }

    /*首先找到帧头*/
    while (*pSrcData != HEADER_SOF)
    {
        DJI_info.err_counts++;
        DJI_info.errState = firstHeadErr;
        pSrcData++;
        if (pSrcData - SrcData > srcSize - 1) // 若二者差值大于本次接收数据，则说明本次数据中未找到帧头
        {
            DJI_info.errState = headErr; // 未找到帧头错误
            return;                      /*最大偏移量为Size-1*/
        }
    }

    /*从帧头开始剩余源数据长度-包含帧头*/
    if (pSrcData >= SrcData + srcSize)
    {
        DJI_info.err_counts++;
        DJI_info.errState = bufSizeErr;
        return;
    }

    while (pSrcData + sizeof(FrameHeader_t) + LEN_CMDID <= SrcData + srcSize) // 至少保证能读到帧头+命令码
    {
        /*得到一包数据*/
        tempData = (Frame_t *)pSrcData;

        /*得到本包纯数据的长度*/
        length = tempData->FrameHeader.DataLength;

        /*判断串口数据是否合理*/
        if (length > Rec_DATA_MAX_SIZE || length == 0)
        {
            DJI_info.errState = lenErr;
            return;
        }

        /*得到本次一帧的完整数据长度*/
        nowFrameLens = GetNowPackageLen(length);

        // 判断是否会出现数组越界
        if ((uint32_t)(nowFrameLens) > (uint32_t)bufSize)
        {
            DJI_info.errState = bufSizeErr;
            return;
        }

        /*当发现本次需要拼包时*/
        if (srcSize - (pSrcData - SrcData) < nowFrameLens)
        {
            uint16_t remaining = srcSize - (pSrcData - SrcData);
            package.nowLen = remaining;
            package.needLen = nowFrameLens - remaining;
            if (package.needLen <= 0 || package.needLen >= Rec_DATA_MAX_SIZE)
            {
                package.needLen = 0;
                DJI_info.errState = pakageLenErr;
                return;
            }
            memcpy(package.data, pSrcData, remaining);
            package.flag = 1;
            return;
        }
        else
            package.flag = 0;

        // 正常解析数据
        RecRefData(tempData, nowFrameLens, &DJI_ReadData);

        /*指向下一数据头*/
        pSrcData += nowFrameLens;
    }
}

#if defined __linux__ || defined _WIN32   //linux环境下直接调用解析函数，无需线程和回调机制

void DJI_ProtocolParse(uint8_t *SrcData, uint16_t srcSize)
{
    DJI_protocol(SrcData, srcSize);
}
#elif defined __arm__   //arm环境下使用线程和回调机制解析数据，初始化时创建线程并挂载回调函数

/***
 * @brief:   接收裁判系统的帧数据并进行解析的线程
 *			接收周期不定,有1Hz的，10Hz的，50Hz的等，具体看裁判系统手册
 * @param:   parameter: None
 * @return:  None
 ***/
static void DJI_Process_thread(void *parameter)
{
    struct DJI_Mxg msg;
    rt_err_t result;

    while (1)
    {
        rt_memset(&msg, 0, sizeof(msg));
        result = rt_mq_recv(&DJI_mq, &msg, sizeof(msg), 500); // 等待回调函数的消息队列
        if (result == RT_EOK)
        {
            rt_device_read(msg.dev, 0, DJI_buffer, msg.size);
            DJI_protocol(DJI_buffer, msg.size); // 对裁判系统数据进行解析
            rt_memset(&DJI_buffer, 0, sizeof(DJI_buffer));
        }
    }
}

/***
 * @brief	串口回调
 * @param	dev 设备，size 字节数
 * @return	成功or失败
 ***/
static rt_err_t DJI_Callback(rt_device_t dev, rt_size_t size)
{
    struct DJI_Mxg msg;
    rt_err_t result;
    msg.dev = dev;
    msg.size = size;

    result = rt_mq_send(&DJI_mq, &msg, sizeof(msg));
    if (result == -RT_EFULL)
        rt_kprintf("DJI: message queue full\n");
    return result;
}

/**
 * @brief 初始化裁判系统接收线程
 * 
 * @return rt_err_t 
 */
rt_err_t Ref_Data_Receive_Init(void)
{
    rt_err_t res = RT_EOK;
    rt_device_t DJI_Serial;

#ifndef BSP_REF_USART_NAME
#error "please Choose ref usart device!"
#endif

    /* 初始化消息队列 */
    res = rt_mq_init(&DJI_mq, "DJI_mq",
                     msg_pool,
                     sizeof(struct DJI_Mxg),
                     sizeof(msg_pool),
                     RT_IPC_FLAG_FIFO);
    if (res != RT_EOK)
        return res;

   rt_thread_t DJI_thread = rt_thread_create("DJI_Read",
                                             DJI_Process_thread,
                                             RT_NULL,
                                             REF_THREAD_STACK_DJI,
                                             REF_THREAD_PRIO_DJI,
                                             REF_THREAD_TICK_DJI);
   if (DJI_thread != RT_NULL)
   {
       rt_thread_startup(DJI_thread);
   }
   else
   {
       return RT_ERROR;
   }

    /* 查找串口设备 */
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT; /* 初始化配置参数 */

    /* step1：查找串口设备 */
    DJI_Serial = rt_device_find(BSP_REF_USART_NAME);
    if (!DJI_Serial)
    {
        rt_kprintf("rt_device_find DJI_UART failed !\n"); // while(1);
        return RT_ERROR;
    }

    /* step2：修改串口配置参数 */
     config.baud_rate = BAUD_RATE_115200; // 修改波特率为 BAUD_RATE_921600
     config.data_bits = DATA_BITS_8;      // 数据位 8
     config.stop_bits = STOP_BITS_1;      // 停止位 1
     config.bufsz = RT_SERIAL_RB_BUFSZ;     //这里传冲区要和RTT系统配置的保持一致
     
    /* step3：控制串口设备。通过控制接口传入命令控制字，与控制参数 */
    rt_device_control(DJI_Serial, RT_DEVICE_CTRL_CONFIG, &config);

    /* step4：配置发送/接收模式 */
#ifdef RT_SERIAL_USING_DMA
    /* DMA 接收模式 */
    res = rt_device_open(DJI_Serial, RT_DEVICE_FLAG_DMA_RX | RT_DEVICE_FLAG_DMA_TX);
    if (res != RT_EOK)
        return res;
#else 
#error "RT_SERIAL_USING_DMA is not defined!"//暂时不支持中断收发，会影响拼包的逻辑
    /* 中断接收模式 */
    res = rt_device_open(DJI_Serial, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
    if (res != RT_EOK)
        return res;
#endif
    /*挂回调*/
    res = rt_device_set_rx_indicate(DJI_Serial, DJI_Callback);
    if (res != RT_EOK)
        return res;

	return RT_EOK;
}
#endif