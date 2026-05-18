#include "referee_comm/zmq_dji_parser.hpp"

extern "C" {
#include "drv_RefReceive.h"
#include "drv_CRC.h"
}

#define GetNowPackageLen(dataLen) (sizeof(FrameHeader_t) + LEN_CMDID + (dataLen) + LEN_TAIL)

void ZmqDjiParser::attach_callback(CmdIDIndex_e index, Callback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_[index] = std::move(cb);
}

int ZmqDjiParser::add_stream() {
    std::lock_guard<std::mutex> lock(mutex_);
    int id = static_cast<int>(streams_.size());
    streams_.emplace_back();
    return id;
}

void ZmqDjiParser::parse(int stream_id, const uint8_t* data, size_t len) {
    if (!data || len == 0 || stream_id < 0) return;

    std::lock_guard<std::mutex> lock(mutex_);
    if (static_cast<size_t>(stream_id) >= streams_.size()) return;

    auto& st = streams_[stream_id];

    // 将新数据追加到缓冲区
    if (len > st.buf.size()) {
        // 单次数据超过整个缓冲区，只取尾部
        data += len - st.buf.size();
        len = st.buf.size();
        st.offset = 0;
    } else if (st.offset + len > st.buf.size()) {
        st.offset = 0;  // 溢出则重置
    }
    memcpy(st.buf.data() + st.offset, data, len);
    st.offset += len;

    // 循环解析缓冲区中的完整帧
    size_t pos = 0;
    while (pos + LEN_HEADER + LEN_CMDID <= st.offset) {
        // 找帧头
        if (st.buf[pos] != HEADER_SOF) {
            pos++;
            continue;
        }

        // 至少需要帧头 + CmdID 才能读 DataLength
        FrameHeader_t header;
        memcpy(&header, st.buf.data() + pos, LEN_HEADER);

        uint16_t data_len = header.DataLength;
        if (data_len > Rec_DATA_MAX_SIZE || data_len == 0) {
            pos++;
            continue;
        }

        size_t frame_len = GetNowPackageLen(data_len);
        if (pos + frame_len > st.offset) break;  // 数据不够，等下次

        // CRC8 校验帧头
        if (!Verify_CRC8_Check_Sum(st.buf.data() + pos, LEN_HEADER)) {
            pos++;
            continue;
        }

        // CRC16 校验整帧
        if (!Verify_CRC16_Check_Sum(st.buf.data() + pos, frame_len)) {
            pos++;
            continue;
        }

        process_frame(st.buf.data() + pos, frame_len);
        pos += frame_len;
    }

    // 移动剩余未解析数据到缓冲区头部
    if (pos > 0 && pos < st.offset) {
        memmove(st.buf.data(), st.buf.data() + pos, st.offset - pos);
        st.offset -= pos;
    } else if (pos >= st.offset) {
        st.offset = 0;
    }
}

void ZmqDjiParser::process_frame(const uint8_t* frame, size_t frame_len) {
    if (frame_len < sizeof(FrameHeader_t) + LEN_CMDID + LEN_TAIL) return;

    const auto* f = reinterpret_cast<const Frame_t*>(frame);

    // 拷贝数据到本地存储
    CmdIDIndex_e idx = cmd_id_to_index(f->CmdID);
    if (idx == refIndex_all) return;

    switch (f->CmdID) {
    case ID_game_state:
        data_.ext_game_state = f->Data.ext_game_state;
        break;
    case ID_game_result:
        data_.ext_game_result = f->Data.ext_game_result;
        break;
    case ID_game_robot_survivors:
        data_.ext_game_robot_survivors = f->Data.ext_game_robot_survivors;
        break;
    case ID_event_data:
        data_.ext_event_data = f->Data.ext_event_data;
        break;
    case ID_referee_warning:
        data_.ext_referee_warning = f->Data.ext_referee_warning;
        break;
    case ID_dart_info:
        data_.ext_dart_info = f->Data.ext_dart_info;
        break;
    case ID_game_robot_status:
        data_.ext_game_robot_status = f->Data.ext_game_robot_status;
        break;
    case ID_power_heat_data:
        data_.ext_power_heat_data = f->Data.ext_power_heat_data;
        break;
    case ID_game_robot_pos:
        data_.ext_game_robot_pos = f->Data.ext_game_robot_pos;
        break;
    case ID_buff_musk:
        data_.ext_buff_musk = f->Data.ext_buff_musk;
        break;
    case ID_robot_hurt:
        data_.ext_robot_hurt = f->Data.ext_robot_hurt;
        break;
    case ID_shoot_data:
        data_.ext_shoot_data = f->Data.ext_shoot_data;
        break;
    case ID_bullet_remaining:
        data_.ext_bullet_remaining = f->Data.ext_bullet_remaining;
        break;
    case ID_rfid_status:
        data_.ext_rfid_status = f->Data.ext_rfid_status;
        break;
    case ID_dart_client_cmd:
        data_.ext_dart_client_cmd = f->Data.ext_dart_client_cmd;
        break;
    case ID_land_robot_location_info:
        data_.ext_ground_robot_position = f->Data.ext_ground_robot_position;
        break;
    case ID_radar_mark_data_t:
        data_.ext_radar_mark_data = f->Data.ext_radar_mark_data;
        break;
    case ID_sentry_info:
        data_.ext_sentry_info = f->Data.ext_sentry_info;
        break;
    case ID_radar_info_t:
        data_.ext_radar_info = f->Data.ext_radar_info;
        break;
    case ID_student_interactive_data:
        data_.ext_rec_user_data = f->Data.ext_rec_user_data;
        break;
    case ID_robot_command_map:
        data_.ext_robot_command_map = f->Data.ext_robot_command_map;
        break;
    case ID_opponent_position_t:
        data_.opponent_position = f->Data.opponent_position;
        break;
    case ID_opponent_health_t:
        data_.opponent_health = f->Data.opponent_health;
        break;
    case ID_opponent_ammo_t:
        data_.opponent_ammo = f->Data.opponent_ammo;
        break;
    case ID_opponent_team_status_t:
        data_.opponent_team_status = f->Data.opponent_team_status;
        break;
    case ID_opponent_buffs_t:
        data_.opponent_buffs = f->Data.opponent_buffs;
        break;
    case ID_opponent_key_t:
        data_.opponent_key = f->Data.opponent_key;
        break;
    default:
        return;
    }

    // 触发回调
    auto it = callbacks_.find(idx);
    if (it != callbacks_.end()) {
        // 回调接收对应字段的指针（与 RefSystem_V2 行为一致）
        void* field_ptr = nullptr;
        switch (f->CmdID) {
        case ID_game_state:             field_ptr = &data_.ext_game_state; break;
        case ID_game_result:            field_ptr = &data_.ext_game_result; break;
        case ID_game_robot_survivors:   field_ptr = &data_.ext_game_robot_survivors; break;
        case ID_event_data:             field_ptr = &data_.ext_event_data; break;
        case ID_referee_warning:        field_ptr = &data_.ext_referee_warning; break;
        case ID_dart_info:              field_ptr = &data_.ext_dart_info; break;
        case ID_game_robot_status:      field_ptr = &data_.ext_game_robot_status; break;
        case ID_power_heat_data:        field_ptr = &data_.ext_power_heat_data; break;
        case ID_game_robot_pos:         field_ptr = &data_.ext_game_robot_pos; break;
        case ID_buff_musk:              field_ptr = &data_.ext_buff_musk; break;
        case ID_robot_hurt:             field_ptr = &data_.ext_robot_hurt; break;
        case ID_shoot_data:             field_ptr = &data_.ext_shoot_data; break;
        case ID_bullet_remaining:       field_ptr = &data_.ext_bullet_remaining; break;
        case ID_rfid_status:            field_ptr = &data_.ext_rfid_status; break;
        case ID_dart_client_cmd:        field_ptr = &data_.ext_dart_client_cmd; break;
        case ID_land_robot_location_info: field_ptr = &data_.ext_ground_robot_position; break;
        case ID_radar_mark_data_t:      field_ptr = &data_.ext_radar_mark_data; break;
        case ID_sentry_info:            field_ptr = &data_.ext_sentry_info; break;
        case ID_radar_info_t:           field_ptr = &data_.ext_radar_info; break;
        case ID_student_interactive_data: field_ptr = &data_.ext_rec_user_data; break;
        case ID_robot_command_map:      field_ptr = &data_.ext_robot_command_map; break;
        case ID_opponent_position_t:    field_ptr = &data_.opponent_position; break;
        case ID_opponent_health_t:      field_ptr = &data_.opponent_health; break;
        case ID_opponent_ammo_t:        field_ptr = &data_.opponent_ammo; break;
        case ID_opponent_team_status_t: field_ptr = &data_.opponent_team_status; break;
        case ID_opponent_buffs_t:       field_ptr = &data_.opponent_buffs; break;
        case ID_opponent_key_t:         field_ptr = &data_.opponent_key; break;
        default: break;
        }
        if (field_ptr) it->second(field_ptr);
    }
}

CmdIDIndex_e ZmqDjiParser::cmd_id_to_index(uint16_t cmd_id) const {
    switch (cmd_id) {
    case ID_game_state:                return Index_game_state;
    case ID_game_result:               return Index_game_result;
    case ID_game_robot_survivors:      return Index_game_robot_survivors;
    case ID_event_data:                return Index_event_data;
    case ID_referee_warning:           return Index_referee_warning;
    case ID_dart_info:                 return Index_dart_info;
    case ID_game_robot_status:         return Index_game_robot_status;
    case ID_power_heat_data:           return Index_power_heat_data;
    case ID_game_robot_pos:            return Index_game_robot_pos;
    case ID_buff_musk:                 return Index_buff_musk;
    case ID_robot_hurt:                return Index_robot_hurt;
    case ID_shoot_data:                return Index_shoot_data;
    case ID_bullet_remaining:          return Index_bullet_remaining;
    case ID_rfid_status:               return Index_rfid_status;
    case ID_dart_client_cmd:           return Index_dart_client_cmd;
    case ID_land_robot_location_info:  return Index_land_robot_location_info;
    case ID_radar_mark_data_t:         return Index_radar_mark_data_t;
    case ID_sentry_info:               return Index_sentry_info;
    case ID_radar_info_t:              return Index_radar_info_t;
    case ID_student_interactive_data:  return Index_student_interactive_data;
    case ID_robot_command_map:         return Index_robot_command_map;
    case ID_opponent_position_t:       return Index_opponent_position_t;
    case ID_opponent_health_t:         return Index_opponent_health_t;
    case ID_opponent_ammo_t:           return Index_opponent_ammo_t;
    case ID_opponent_team_status_t:    return Index_opponent_team_status_t;
    case ID_opponent_buffs_t:          return Index_opponent_buffs_t;
    case ID_opponent_key_t:            return Index_opponent_key_t;
    default:                           return refIndex_all;
    }
}
