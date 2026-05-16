#include "referee_comm/referee_callbacks.hpp"
#include "referee_comm/referee_comm_node.hpp"

extern "C" {
#include "mod_RefSystem.h"
}

void robot_status_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received robot status data");
    auto* robot_status = static_cast<ext_game_robot_status_t*>(data);
    auto& msg = node->robot_status_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    msg.robot_id = robot_status->robot_id;
    msg.robot_level = robot_status->robot_level;
    msg.current_hp = robot_status->remain_HP;
    msg.maximum_hp = robot_status->max_HP;
    msg.shooter_barrel_cooling_value = robot_status->shooter_cooling_rate;
    msg.shooter_barrel_heat_limit = robot_status->shooter_cooling_limit;
    msg.chassis_power_limit = robot_status->chassis_power_limit;
    msg.power_management_gimbal_output = robot_status->mains_power.mains_power_gimbal_output;
    msg.power_management_chassis_output = robot_status->mains_power.mains_power_chassis_output;
    msg.power_management_shooter_output = robot_status->mains_power.mains_power_shooter_output;
    node->robot_status_pub()->publish(msg);
}

void dart_info_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received dart info data");
    auto* dart_info = static_cast<ext_dart_info_t*>(data);
    auto& msg = node->dart_info_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    msg.dart_remaining_time = dart_info->dart_remaining_time;
    msg.recent_hit_target = (dart_info->dart_info >> 0) & 0x07;
    msg.accumulated_hit_count = (dart_info->dart_info >> 3) & 0x07;
    msg.selected_target = (dart_info->dart_info >> 6) & 0x07;
    node->dart_info_pub()->publish(msg);
}

void radar_mark_data_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received radar mark data");
    auto* radar_mark_data = static_cast<ext_radar_mark_data_t*>(data);
    auto& msg = node->radar_mark_data_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    for (int i = 0; i < 12; ++i) {
        msg.mark_progress[i] = (radar_mark_data->mark_progress >> i) & 0x01;
    }
    node->radar_mark_data_pub()->publish(msg);
}

void game_status_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received game status data");
    auto* game_status = static_cast<ext_game_state_t*>(data);
    auto& msg = node->game_status_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    msg.game_type = game_status->game_data.game_type;
    msg.game_progress = game_status->game_data.game_progress;
    msg.stage_remain_time = game_status->stage_remain_time;
    msg.sync_time_stamp = game_status->SyncTimeStamp;
    node->game_status_pub()->publish(msg);
}

void game_robot_hp_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received game robot HP data");
    auto* game_robot_hp = static_cast<ext_game_robot_survivors_t*>(data);
    auto& msg = node->game_robot_hp_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    msg.ally_1_robot_hp = game_robot_hp->ally_1_robot_HP;
    msg.ally_2_robot_hp = game_robot_hp->ally_2_robot_HP;
    msg.ally_3_robot_hp = game_robot_hp->ally_3_robot_HP;
    msg.ally_4_robot_hp = game_robot_hp->ally_4_robot_HP;
    msg.reserved = game_robot_hp->reserved;
    msg.ally_7_robot_hp = game_robot_hp->ally_7_robot_HP;
    msg.ally_outpost_hp = game_robot_hp->ally_outpost_HP;
    msg.ally_base_hp = game_robot_hp->ally_base_HP;
    node->game_robot_hp_pub()->publish(msg);
}

void radar_info_cb(RefereeCommNode* node, void* data) {
    RCLCPP_INFO(node->get_logger(), "Received radar info data");
    auto* radar_info = static_cast<ext_radar_info_t*>(data);
    auto& msg = node->radar_info_msg();
    msg.header.stamp = node->get_clock()->now();
    msg.header.frame_id = "referee";

    msg.double_vulnerability_count_remaining = (radar_info->radar_info >> 0) & 0x03;
    msg.is_double_vulnerability_active = (radar_info->radar_info >> 2) & 0x01;
    msg.interference_difficulty_level = (radar_info->radar_info >> 3) & 0x03;
    msg.can_modify_password = (radar_info->radar_info >> 5) & 0x01;
    node->radar_info_pub()->publish(msg);

    // 干扰波难度变化时通知 GNURadio
    node->notify_difficulty_change(msg.interference_difficulty_level);
}
