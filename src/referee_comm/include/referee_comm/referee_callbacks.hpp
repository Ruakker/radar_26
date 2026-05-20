#pragma once

class RefereeCommNode;

void robot_status_cb(RefereeCommNode* node, void* data);
void dart_info_cb(RefereeCommNode* node, void* data);
void radar_mark_progress_cb(RefereeCommNode* node, void* data);
void game_status_cb(RefereeCommNode* node, void* data);
void game_robot_hp_cb(RefereeCommNode* node, void* data);
void radar_info_cb(RefereeCommNode* node, void* data);
