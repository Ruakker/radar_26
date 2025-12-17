import threading
import time
from enum import Enum

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from dataclasses import dataclass

try:
    from interfaces.msg import (
        TargetPos,
        DartStatus,
        RadarDecision,
        RadarMarkProgress,
        RobotStatus,
        SentryInfo,
        RadarClientCmd,
        RadarCustomCmd,
        RadarDecisionCmd,
    )
except ImportError:
    # Fallback or warning
    DartStatus = None
    RadarDecision = None
    RadarMarkProgress = None
    RobotStatus = None
    SentryInfo = None
    RadarCustomCmd = None
    RadarClientCmd = None
    RadarDecisionCmd = None


class FACTION(Enum):
    RED = 0
    BLUE = 1
    UNKNOWN = 2


class RadarTriggerState(Enum):
    IDLE = 0
    TRIGGERING = 1


# --- Data Structures (Decoupled from serial_protocol.py) ---
# These classes mimic the structure of serial_protocol classes but without ctypes/packing logic.
# They are used to hold data internally and interface with MainEventLoop.


class RadarCustomCmdMessage:
    """
    向其他机器人发送的双方机器人坐标与飞镖预警信息
    """

    def __init__(self, **kwargs):
        self.time_stamp = kwargs.get("time_stamp", 0.0)

        self.b1_hero_x = kwargs.get("b1_hero_x", 0)
        self.b1_hero_y = kwargs.get("b1_hero_y", 0)
        self.b2_engineer_x = kwargs.get("b2_engineer_x", 0)
        self.b2_engineer_y = kwargs.get("b2_engineer_y", 0)
        self.b3_infantry_x = kwargs.get("b3_infantry_x", 0)
        self.b3_infantry_y = kwargs.get("b3_infantry_y", 0)
        self.b4_infantry_x = kwargs.get("b4_infantry_x", 0)
        self.b4_infantry_y = kwargs.get("b4_infantry_y", 0)
        self.b6_aerial_x = kwargs.get("b6_aerial_x", 0)
        self.b6_aerial_y = kwargs.get("b6_aerial_y", 0)
        self.b7_sentry_x = kwargs.get("b7_sentry_x", 0)
        self.b7_sentry_y = kwargs.get("b7_sentry_y", 0)

        self.r1_hero_x = kwargs.get("r1_hero_x", 0)
        self.r1_hero_y = kwargs.get("r1_hero_y", 0)
        self.r2_engineer_x = kwargs.get("r2_engineer_x", 0)
        self.r2_engineer_y = kwargs.get("r2_engineer_y", 0)
        self.r3_infantry_x = kwargs.get("r3_infantry_x", 0)
        self.r3_infantry_y = kwargs.get("r3_infantry_y", 0)
        self.r4_infantry_x = kwargs.get("r4_infantry_x", 0)
        self.r4_infantry_y = kwargs.get("r4_infantry_y", 0)
        self.r6_aerial_x = kwargs.get("r6_aerial_x", 0)
        self.r6_aerial_y = kwargs.get("r6_aerial_y", 0)
        self.r7_sentry_x = kwargs.get("r7_sentry_x", 0)
        self.r7_sentry_y = kwargs.get("r7_sentry_y", 0)

        self.dart_warning = kwargs.get("dart_warning", 0)


class RadarClientCmdMessage:
    """
    向裁判系统发送的双方机器人定位信息
    """

    def __init__(self, **kwargs):
        self.time_stamp = kwargs.get("time_stamp", 0.0)

        self.b1_hero_x = kwargs.get("b1_hero_x", 0)
        self.b1_hero_y = kwargs.get("b1_hero_y", 0)
        self.b2_engineer_x = kwargs.get("b2_engineer_x", 0)
        self.b2_engineer_y = kwargs.get("b2_engineer_y", 0)
        self.b3_infantry_x = kwargs.get("b3_infantry_x", 0)
        self.b3_infantry_y = kwargs.get("b3_infantry_y", 0)
        self.b4_infantry_x = kwargs.get("b4_infantry_x", 0)
        self.b4_infantry_y = kwargs.get("b4_infantry_y", 0)
        self.b6_aerial_x = kwargs.get("b6_aerial_x", 0)
        self.b6_aerial_y = kwargs.get("b6_aerial_y", 0)
        self.b7_sentry_x = kwargs.get("b7_sentry_x", 0)
        self.b7_sentry_y = kwargs.get("b7_sentry_y", 0)

        self.r1_hero_x = kwargs.get("r1_hero_x", 0)
        self.r1_hero_y = kwargs.get("r1_hero_y", 0)
        self.r2_engineer_x = kwargs.get("r2_engineer_x", 0)
        self.r2_engineer_y = kwargs.get("r2_engineer_y", 0)
        self.r3_infantry_x = kwargs.get("r3_infantry_x", 0)
        self.r3_infantry_y = kwargs.get("r3_infantry_y", 0)
        self.r4_infantry_x = kwargs.get("r4_infantry_x", 0)
        self.r4_infantry_y = kwargs.get("r4_infantry_y", 0)
        self.r6_aerial_x = kwargs.get("r6_aerial_x", 0)
        self.r6_aerial_y = kwargs.get("r6_aerial_y", 0)
        self.r7_sentry_x = kwargs.get("r7_sentry_x", 0)
        self.r7_sentry_y = kwargs.get("r7_sentry_y", 0)


class SentryInfoMessage:
    """
    从哨兵机器人接收的我方机器人定位信息
    """

    def __init__(self, **kwargs):
        self.f1_hero_x = kwargs.get("f1_hero_x", 0)
        self.f1_hero_y = kwargs.get("f1_hero_y", 0)
        self.f2_engineer_x = kwargs.get("f2_engineer_x", 0)
        self.f2_engineer_y = kwargs.get("f2_engineer_y", 0)
        self.f3_infantry_x = kwargs.get("f3_infantry_x", 0)
        self.f3_infantry_y = kwargs.get("f3_infantry_y", 0)
        self.f4_infantry_x = kwargs.get("f4_infantry_x", 0)
        self.f4_infantry_y = kwargs.get("f4_infantry_y", 0)
        self.f7_sentry_x = kwargs.get("f7_sentry_x", 0)
        self.f7_sentry_y = kwargs.get("f7_sentry_y", 0)


class DartStatusMessage:
    """
    我方飞镖状态信息
    """

    def __init__(self, **kwargs):
        self.dart_remaining_time = kwargs.get("dart_remaining_time", 0)
        self.recent_hit_target = kwargs.get("recent_hit_target", 0)
        self.accumulated_hit_count = kwargs.get("accumulated_hit_count", 0)
        self.selected_target = kwargs.get("selected_target", 0)


class RadarMarkProgressMessage:
    """
    雷达标记进度信息
    """

    def __init__(self, **kwargs):
        self.e1_hero = kwargs.get("e1_hero", 0)
        self.e2_engineer = kwargs.get("e2_engineer", 0)
        self.e3_infantry = kwargs.get("e3_infantry", 0)
        self.e4_infantry = kwargs.get("e4_infantry", 0)
        self.e7_sentry = kwargs.get("e7_sentry", 0)
        self.f1_hero = kwargs.get("f1_hero", 0)
        self.f2_engineer = kwargs.get("f2_engineer", 0)
        self.f3_infantry = kwargs.get("f3_infantry", 0)
        self.f4_infantry = kwargs.get("f4_infantry", 0)
        self.f7_sentry = kwargs.get("f7_sentry", 0)


class RadarDecisionMessage:
    """
    雷达双倍易伤与干扰波信息
    """

    def __init__(self, **kwargs):
        self.double_vulnerability_count = kwargs.get("double_vulnerability_count", 0)
        self.is_double_vulnerability = kwargs.get("is_double_vulnerability", 0)
        self.interference_difficulty_level = kwargs.get(
            "interference_difficulty_level", 0
        )
        self.can_modify_password = kwargs.get("can_modify_password", 0)


class RadarDecisionCmdMessage:
    """
    向裁判系统发送的雷达自主决策信息
    """

    def __init__(self, **kwargs):
        self.time_stamp = kwargs.get("time_stamp", 0.0)

        self.trigger_double_vulnerability = kwargs.get(
            "trigger_double_vulnerability", 0
        )
        self.trigger_password_cmd = kwargs.get("trigger_password_cmd", 0)
        self.password = kwargs.get("password", [0] * 6)


class RobotStatusMessage:
    """
    机器人状态信息
    """

    def __init__(self, **kwargs):
        self.robot_id = kwargs.get("robot_id", 0)
        self.robot_level = kwargs.get("robot_level", 0)
        self.current_hp = kwargs.get("current_hp", 0)
        self.max_hp = kwargs.get("max_hp", 0)
        self.shooter_barrel_cooling_value = kwargs.get(
            "shooter_barrel_cooling_value", 0
        )
        self.shooter_barrel_heat_limit = kwargs.get("shooter_barrel_heat_limit", 0)
        self.chassis_power_limit = kwargs.get("chassis_power_limit", 0)
        self.power_management_gimbal_output = kwargs.get(
            "power_management_gimbal_output", 0
        )
        self.power_management_chassis_output = kwargs.get(
            "power_management_chassis_output", 0
        )
        self.power_management_shooter_output = kwargs.get(
            "power_management_shooter_output", 0
        )


class RefereeRosClient(Node):
    _instance = None

    def __init__(self):
        super().__init__("referee_ros_client")

        if self.__class__._instance is not None:
            raise RuntimeError("RefereeRosClient is a singleton")
        self.__class__._instance = self

        # Configuration
        self.declare_parameter("referee.topic_robot_status", "/referee/robot_status")
        self.declare_parameter("referee.topic_dart_status", "/referee/dart_status")
        self.declare_parameter(
            "referee.topic_radar_mark", "/referee/radar_mark_progress"
        )
        self.declare_parameter(
            "referee.topic_radar_decision", "/referee/radar_decision"
        )
        self.declare_parameter("referee.topic_sentry_info", "/referee/sentry_info")

        self.declare_parameter(
            "referee.topic_radar_client_cmd", "/referee/radar_client_cmd"
        )
        self.declare_parameter(
            "referee.topic_radar_decision_cmd", "/referee/radar_decision_cmd"
        )
        self.declare_parameter(
            "referee.topic_radar_custom_cmd", "/referee/radar_custom_cmd"
        )

        # Status flags
        self.sentry_connected_flag = False
        self.referee_connected_flag = False
        self.sentry_disconnect_counter = 0
        self.referee_disconnect_counter = 0
        self.faction = FACTION.UNKNOWN

        # Data containers
        self.radar_custom_cmd_msg = RadarCustomCmdMessage()
        self.radar_client_cmd_msg = RadarClientCmdMessage()
        self.sentry_info_msg = SentryInfoMessage()
        self.dart_info = DartStatusMessage()
        self.radar_mark_progress_msg = RadarMarkProgressMessage()
        self.radar_decision_msg = RadarDecisionMessage()
        self.radar_decision_cmd_msg = RadarDecisionCmdMessage()
        self.robot_status_msg = RobotStatusMessage()

        # Logic state
        self.dart_target = 0
        self.last_dart_target = 0
        self.dart_target_4_counter = 0
        self.dart_target_4_fixed = False
        self.double_vulnerability_count = 0
        self.is_double_vulnerability = 0
        self.request_count = 0
        self.trigger_state = RadarTriggerState.IDLE

        # Subscribers
        if RobotStatus:
            topic_name = self.get_parameter("referee.topic_robot_status").value
            if topic_name:
                self.create_subscription(
                    msg_type=RobotStatus,
                    topic=topic_name,
                    callback=self.robot_status_cb,
                    qos_profile=1,
                )
        if DartStatus:
            topic_name = self.get_parameter("referee.topic_dart_status").value
            if topic_name:
                self.create_subscription(
                    msg_type=DartStatus,
                    topic=topic_name,
                    callback=self.dart_status_cb,
                    qos_profile=1,
                )
        if RadarMarkProgress:
            topic_name = self.get_parameter("referee.topic_radar_mark").value
            if topic_name:
                self.create_subscription(
                    msg_type=RadarMarkProgress,
                    topic=topic_name,
                    callback=self.radar_mark_progress_cb,
                    qos_profile=1,
                )
        if RadarDecision:
            topic_name = self.get_parameter("referee.topic_radar_decision").value
            if topic_name:
                self.create_subscription(
                    msg_type=RadarDecision,
                    topic=topic_name,
                    callback=self.radar_decision_cb,
                    qos_profile=1,
                )
        if SentryInfo:
            topic_name = self.get_parameter("referee.topic_sentry_info").value
            if topic_name:
                self.create_subscription(
                    msg_type=SentryInfo,
                    topic=topic_name,
                    callback=self.sentry_info_cb,
                    qos_profile=1,
                )
        # Publishers
        self.pub_client_cmd = None
        self.pub_custom_cmd = None
        self.pub_decision_cmd = None

        if RadarClientCmd:
            topic_name = self.get_parameter("referee.topic_radar_client_cmd").value
            if topic_name:
                self.pub_client_cmd = self.create_publisher(
                    RadarClientCmd, topic_name, 10
                )
        if RadarCustomCmd:
            topic_name = self.get_parameter("referee.topic_radar_custom_cmd").value
            if topic_name:
                self.pub_custom_cmd = self.create_publisher(
                    RadarCustomCmd, topic_name, 10
                )
        if RadarDecisionCmd:
            topic_name = self.get_parameter("referee.topic_radar_decision_cmd").value
            if topic_name:
                self.pub_decision_cmd = self.create_publisher(
                    RadarDecisionCmd, topic_name, 10
                )

        # Timer for main loop
        self.create_timer(0.04, self.timer_callback)
        self.radar_cmd_cnt = 0
        self._spin_thread = None
        self._executor = None

    def start(self):
        """Start the ROS node spinning in a background thread."""
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self.get_logger().warning("RefereeRosClient is already running.")
            return True

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()
        self.get_logger().info("RefereeRosClient started.")
        return True

    def close(self):
        """Stop the node."""
        if self._executor:
            self._executor.shutdown()
            self._executor = None

        if self._spin_thread:
            self._spin_thread.join()
            self._spin_thread = None
        self.get_logger().info("RefereeRosClient stopped.")

    def is_referee_connected(self):
        return self.referee_connected_flag

    def is_sentry_connected(self):
        return self.sentry_connected_flag

    def get_faction(self):
        return self.faction

    def pack_radar_decision_message(self) -> RadarDecisionMessage:
        """打包雷达决策信息"""
        return RadarDecisionMessage(
            is_blue=self.faction == FACTION.BLUE, radar_cmd=self.request_count
        )

    # Callbacks
    def robot_status_cb(self, msg):
        self.referee_connected_flag = True
        self.referee_disconnect_counter = 0
        # Assuming msg has fields matching RobotStatusMessage or we map them
        # For now, just update faction logic
        if hasattr(msg, "robot_id"):
            if msg.robot_id < 100:
                self.faction = FACTION.RED
            else:
                self.faction = FACTION.BLUE

    def dart_status_cb(self, msg):
        self.referee_connected_flag = True
        self.referee_disconnect_counter = 0
        # Map msg fields to self.dart_info
        # self.dart_info.selected_target = msg.selected_target
        # ...
        if hasattr(msg, "selected_target"):
            self.dart_target = msg.selected_target
            # Update other fields if needed

    def radar_mark_progress_cb(self, msg):
        self.referee_connected_flag = True
        self.referee_disconnect_counter = 0
        # Update self.radar_mark_progress_msg
        pass

    def radar_decision_cb(self, msg):
        self.referee_connected_flag = True
        self.referee_disconnect_counter = 0
        # Update self.radar_info_msg
        if hasattr(msg, "is_double_vulnerability"):
            self.is_double_vulnerability = msg.is_double_vulnerability
        if hasattr(msg, "double_vulnerability_count"):
            self.double_vulnerability_count = msg.double_vulnerability_count

    def sentry_info_cb(self, msg):
        self.sentry_connected_flag = True
        self.sentry_disconnect_counter = 0
        # Update self.sentry2radar_msg

    def _pack_multi_target_pos(self, source_msg):
        """Helper to pack target positions from a message object."""
        all_units_coords = [
            (source_msg.r1_hero_x, source_msg.r1_hero_y),
            (source_msg.r2_engineer_x, source_msg.r2_engineer_y),
            (source_msg.r3_infantry_x, source_msg.r3_infantry_y),
            (source_msg.r4_infantry_x, source_msg.r4_infantry_y),
            (source_msg.r6_aerial_x, source_msg.r6_aerial_y),
            (source_msg.r7_sentry_x, source_msg.r7_sentry_y),
            (source_msg.b1_hero_x, source_msg.b1_hero_y),
            (source_msg.b2_engineer_x, source_msg.b2_engineer_y),
            (source_msg.b3_infantry_x, source_msg.b3_infantry_y),
            (source_msg.b4_infantry_x, source_msg.b4_infantry_y),
            (source_msg.b6_aerial_x, source_msg.b6_aerial_y),
            (source_msg.b7_sentry_x, source_msg.b7_sentry_y),
        ]

        multi_target_pos_list = []
        for x, y in all_units_coords:
            target = TargetPos()
            target.x = x
            target.y = y
            multi_target_pos_list.append(target)
        return multi_target_pos_list

    def _pack_ros_time_stamp(self, time_stamp_float: float) -> Time:
        ros_time_stamp = Time()
        ros_time_stamp.sec = int(time_stamp_float)
        ros_time_stamp.nanosec = int((time_stamp_float - ros_time_stamp.sec) * 1e9)
        return ros_time_stamp

    def publish_radar_custom_cmd(self):
        if RadarCustomCmd is None or self.pub_custom_cmd is None:
            self.get_logger().warning(
                "[RefereeRos] RadarCustomCmd or publisher not available."
            )
            return
        msg = RadarCustomCmd()
        msg.header = Header()
        msg.header.stamp = self._pack_ros_time_stamp(
            self.radar_custom_cmd_msg.time_stamp
        )
        msg.header.frame_id = "camera_detector"
        msg.dart_warning = self.radar_custom_cmd_msg.dart_warning
        msg.multi_target_pos = self._pack_multi_target_pos(self.radar_custom_cmd_msg)
        self.pub_custom_cmd.publish(msg)

    def publish_radar_client_cmd(self):
        if RadarClientCmd is None or self.pub_client_cmd is None:
            self.get_logger().warning(
                "[RefereeRos] RadarClientCmd or publisher not available."
            )
            return
        msg = RadarClientCmd()
        msg.header = Header()
        msg.header.stamp = self._pack_ros_time_stamp(
            self.radar_client_cmd_msg.time_stamp
        )
        msg.header.frame_id = "camera_detector"
        msg.multi_target_pos = self._pack_multi_target_pos(self.radar_client_cmd_msg)
        self.pub_client_cmd.publish(msg)

    def publish_radar_decision_cmd(self):
        if RadarDecisionCmd is None or self.pub_decision_cmd is None:
            self.get_logger().warning(
                "[RefereeRos] RadarDecisionCmd or publisher not available."
            )
            return
        msg = RadarDecisionCmd()
        msg.header = Header()
        msg.header.stamp = self._pack_ros_time_stamp(
            self.radar_decision_cmd_msg.time_stamp
        )
        msg.header.frame_id = "camera_detector"
        msg.trigger_double_vulnerability = (
            self.radar_decision_cmd_msg.trigger_double_vulnerability
        )
        msg.trigger_password_cmd = self.radar_decision_cmd_msg.trigger_password_cmd
        msg.password = self.radar_decision_cmd_msg.password
        self.pub_decision_cmd.publish(msg)

    # Main Loop
    def timer_callback(self):
        self.sentry_disconnect_counter += 1
        if (
            self.sentry_disconnect_counter > 3
        ):
            self.sentry_connected_flag = False
            self.sentry_disconnect_counter = 0

        self.referee_disconnect_counter += 1
        if (
            self.referee_disconnect_counter > 3
        ):
            self.referee_connected_flag = False
            self.referee_disconnect_counter = 0

        self.radar_cmd_cnt += 1

        # Send to other robots
        self.publish_radar_custom_cmd()

        # Send to Client
        self.publish_radar_client_cmd()

        if self.radar_cmd_cnt % 3 == 0:
            # Double vulnerability logic
            if self.trigger_state == RadarTriggerState.IDLE:
                if (
                    self.double_vulnerability_count > 0
                    and self.is_double_vulnerability == 0
                ):
                    if (self.last_dart_target in [0, 1, 2, 3]) and (
                        self.dart_target == 4
                    ):
                        self.dart_target_4_counter += 1
                        self.dart_target_4_fixed = True
                    elif self.dart_target in [0, 1, 2, 3]:
                        self.dart_target_4_counter = 0
                        self.dart_target_4_fixed = False

                    if self.dart_target_4_fixed and self.dart_target_4_counter >= 1:
                        self.get_logger().warning(
                            "[RefereeRos] Triggering double vulnerability."
                        )
                        self.request_count += 1
                        self.trigger_state = RadarTriggerState.TRIGGERING
            else:
                # Triggering
                self.publish_radar_decision_cmd()

                if (
                    self.is_double_vulnerability == 1
                    or self.double_vulnerability_count == 0
                ):
                    self.trigger_state = RadarTriggerState.IDLE
                    self.get_logger().info(
                        "[RefereeRos] Double vulnerability triggered/reset."
                    )
                    self.dart_target_4_counter = 0
                    self.dart_target_4_fixed = False

            self.last_dart_target = self.dart_target
