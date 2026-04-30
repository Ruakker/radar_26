import threading
import time
from enum import Enum

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from tracker.CascadeMatchTracker.type import RefereeDivision2dPosition

from radar_interfaces.msg import (
    EnemyAerialDartStatus,
    GameStatus,
    GameRobotHP,
    TargetPos,
    DartInfo,
    RadarInfo,
    RadarMarkData,
    RobotStatus,
    SentryInfo,
    RadarClientCmd,
    RadarCustomCmd,
    RadarDecisionCmd,
)


class FACTION(Enum):
    RED = 0
    BLUE = 1
    UNKNOWN = 2  ## take UNKNOWN as RED by default


class RadarTriggerState(Enum):
    IDLE = 0
    TRIGGERING = 1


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
    F1英雄、F2工程、F3步兵、F4步兵、F7哨兵
    """

    def __init__(self, **kwargs):
        self.f_target_pos: list[RefereeDivision2dPosition] = kwargs.get(
            "f_target_pos", [RefereeDivision2dPosition() for _ in range(5)]
        )


class DartInfoMessage:
    """
    我方飞镖状态信息
    """

    def __init__(self, **kwargs):
        self.dart_remaining_time: int = kwargs.get("dart_remaining_time", 0)
        self.recent_hit_target: int = kwargs.get("recent_hit_target", 0)
        self.accumulated_hit_count: int = kwargs.get("accumulated_hit_count", 0)
        self.selected_target: int = kwargs.get("selected_target", 0)


class EnemyAerialDartStatusMessage:
    """
    敌方无人机与敌方飞镖闸门状态（来自LiDAR检测）
    """

    def __init__(self, **kwargs):
        self.enemy_aerial_valid: bool = kwargs.get("enemy_aerial_valid", False)
        self.enemy_aerial_x: float = kwargs.get("enemy_aerial_x", 0.0)
        self.enemy_aerial_y: float = kwargs.get("enemy_aerial_y", 0.0)
        self.enemy_aerial_z: float = kwargs.get("enemy_aerial_z", 0.0)
        self.aerial_largest_cluster_size: int = kwargs.get(
            "aerial_largest_cluster_size", 0
        )
        self.aerial_total_clusters: int = kwargs.get("aerial_total_clusters", 0)
        self.enemy_dart_gate_active: bool = kwargs.get("enemy_dart_gate_active", False)
        self.dart_gate_cloud_size: int = kwargs.get("dart_gate_cloud_size", 0)


class RadarMarkDataMessage:
    """
    雷达标记进度信息
    """

    def __init__(self, **kwargs):
        self.e1_hero = kwargs.get("e1_hero", 0)
        self.e2_engineer = kwargs.get("e2_engineer", 0)
        self.e3_infantry = kwargs.get("e3_infantry", 0)
        self.e4_infantry = kwargs.get("e4_infantry", 0)
        self.e6_aerial = kwargs.get("e6_aerial", 0)
        self.e7_sentry = kwargs.get("e7_sentry", 0)
        self.f1_hero = kwargs.get("f1_hero", 0)
        self.f2_engineer = kwargs.get("f2_engineer", 0)
        self.f3_infantry = kwargs.get("f3_infantry", 0)
        self.f4_infantry = kwargs.get("f4_infantry", 0)
        self.f6_aerial = kwargs.get("f6_aerial", 0)
        self.f7_sentry = kwargs.get("f7_sentry", 0)


class RadarInfoMessage:
    """
    雷达双倍易伤与干扰波信息
    """

    def __init__(self, **kwargs):
        self.double_vulnerability_count_remaining = kwargs.get(
            "double_vulnerability_count_remaining", 0
        )
        self.is_double_vulnerability_active = kwargs.get(
            "is_double_vulnerability_active", 0
        )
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


class RefereeRosClient(Node):
    _instance = None

    def __init__(self):
        super().__init__("referee_ros_client")

        if self.__class__._instance is not None:
            raise RuntimeError("RefereeRosClient is a singleton")
        self.__class__._instance = self

        # Configuration
        self.declare_parameter("referee.topic_robot_status", "/referee/robot_status")
        self.declare_parameter("referee.topic_game_status", "/referee/game_status")
        self.declare_parameter("referee.topic_game_robot_hp", "/referee/game_robot_hp")
        self.declare_parameter("referee.topic_dart_status", "/referee/dart_info")
        self.declare_parameter(
            "referee.topic_radar_mark", "/referee/radar_mark_data"
        )
        self.declare_parameter(
            "referee.topic_radar_decision", "/referee/radar_info"
        )
        self.declare_parameter("referee.topic_sentry_info", "/referee/sentry_info")
        self.declare_parameter(
            "perception.topic_enemy_aerial_dart_status",
            "/perception/enemy_aerial_dart_status",
        )
        self.declare_parameter("perception.enemy_aerial_dart_timeout_sec", 1.2)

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
        self.last_sentry_msg_time = 0.0
        self.last_referee_msg_time = 0.0
        self.last_enemy_aerial_dart_msg_time = 0.0
        self.faction = FACTION.UNKNOWN

        # Data containers
        self.radar_custom_cmd_msg = RadarCustomCmdMessage()
        self.radar_client_cmd_msg = RadarClientCmdMessage()
        self.sentry_info_msg = SentryInfoMessage()
        self.dart_info = DartInfoMessage()
        self.enemy_aerial_dart_info = EnemyAerialDartStatusMessage()
        self.radar_mark_data_msg = RadarMarkDataMessage()
        self.radar_info_msg = RadarInfoMessage()
        self.radar_decision_cmd_msg = RadarDecisionCmdMessage()

        # Logic state
        self.dart_target = 0
        self.last_dart_target = 0
        self.dart_target_4_counter = 0
        self.dart_target_4_fixed = False
        self.stage_remain_time = 99999
        self.outpost_hp = 750
        self.base_hp = 5000
        self.request_count = 0
        self.trigger_state = RadarTriggerState.IDLE
        self.triggered_cnt = 0
        self.timer_cnt = 0

        # Subscribers
        if RobotStatus:
            topic_name = self.get_parameter("referee.topic_robot_status").value
            if topic_name:
                self.create_subscription(
                    msg_type=RobotStatus,
                    topic=topic_name,
                    callback=self.robot_status_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if GameStatus:
            topic_name = self.get_parameter("referee.topic_game_status").value
            if topic_name:
                self.create_subscription(
                    msg_type=GameStatus,
                    topic=topic_name,
                    callback=self.game_status_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if GameRobotHP:
            topic_name = self.get_parameter("referee.topic_game_robot_hp").value
            if topic_name:
                self.create_subscription(
                    msg_type=GameRobotHP,
                    topic=topic_name,
                    callback=self.game_robot_hp_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if DartInfo:
            topic_name = self.get_parameter("referee.topic_dart_status").value
            if topic_name:
                self.create_subscription(
                    msg_type=DartInfo,
                    topic=topic_name,
                    callback=self.dart_status_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if RadarMarkData:
            topic_name = self.get_parameter("referee.topic_radar_mark").value
            if topic_name:
                self.create_subscription(
                    msg_type=RadarMarkData,
                    topic=topic_name,
                    callback=self.radar_mark_progress_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if RadarInfo:
            topic_name = self.get_parameter("referee.topic_radar_decision").value
            if topic_name:
                self.create_subscription(
                    msg_type=RadarInfo,
                    topic=topic_name,
                    callback=self.radar_decision_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if SentryInfo:
            topic_name = self.get_parameter("referee.topic_sentry_info").value
            if topic_name:
                self.create_subscription(
                    msg_type=SentryInfo,
                    topic=topic_name,
                    callback=self.sentry_info_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        if EnemyAerialDartStatus:
            topic_name = self.get_parameter(
                "perception.topic_enemy_aerial_dart_status"
            ).value
            if topic_name:
                self.create_subscription(
                    msg_type=EnemyAerialDartStatus,
                    topic=topic_name,
                    callback=self.enemy_aerial_dart_status_cb,
                    qos_profile=qos_profile_sensor_data,
                )
        # Publishers
        self.pub_client_cmd = None
        self.pub_custom_cmd = None
        self.pub_decision_cmd = None

        if RadarClientCmd:
            topic_name = self.get_parameter("referee.topic_radar_client_cmd").value
            if topic_name:
                self.pub_client_cmd = self.create_publisher(
                    msg_type=RadarClientCmd,
                    topic=topic_name,
                    qos_profile=qos_profile_sensor_data,
                )
        if RadarCustomCmd:
            topic_name = self.get_parameter("referee.topic_radar_custom_cmd").value
            if topic_name:
                self.pub_custom_cmd = self.create_publisher(
                    msg_type=RadarCustomCmd,
                    topic=topic_name,
                    qos_profile=qos_profile_sensor_data,
                )
        if RadarDecisionCmd:
            topic_name = self.get_parameter("referee.topic_radar_decision_cmd").value
            if topic_name:
                self.pub_decision_cmd = self.create_publisher(
                    msg_type=RadarDecisionCmd,
                    topic=topic_name,
                    qos_profile=qos_profile_sensor_data,
                )

        # Timer for checking connections and triggering events
        self.create_timer(0.1, self.timer_callback)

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

    def _trigger_double_vulnerability(self):
        # triggered
        if (
            self.radar_info_msg.is_double_vulnerability_active == 1
            or self.radar_info_msg.double_vulnerability_count_remaining == 0
        ):
            self.trigger_state = RadarTriggerState.IDLE
            self.get_logger().info("[RefereeRos] Double vulnerability triggered/reset.")
            self.dart_target_4_counter = 0
            self.dart_target_4_fixed = False
            self.triggered_cnt += 1
            return

        # triggering
        self.radar_decision_cmd_msg.trigger_double_vulnerability = (
            3 - self.radar_info_msg.double_vulnerability_count_remaining
        )
        self.publish_radar_decision_cmd()

    # Callbacks
    def robot_status_cb(self, msg: RobotStatus):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()

        if msg.robot_id < 100:
            self.faction = FACTION.RED
        else:
            self.faction = FACTION.BLUE

    def game_status_cb(self, msg: GameStatus):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()

        self.stage_remain_time = msg.stage_remain_time

        # Double vulnerability logic
        if self.trigger_state == RadarTriggerState.IDLE:
            if (
                self.radar_info_msg.double_vulnerability_count_remaining >= 2
                and self.radar_info_msg.is_double_vulnerability_active == 0
                and self.stage_remain_time < 210
            ) or (
                self.radar_info_msg.double_vulnerability_count_remaining >= 1
                and self.radar_info_msg.is_double_vulnerability_active == 0
                and self.stage_remain_time < 120
            ):
                self.get_logger().warning(
                    "[RefereeRos] Resetting double vulnerability count due to stage time."
                )
                self.request_count += 1
                self.trigger_state = RadarTriggerState.TRIGGERING

    def game_robot_hp_cb(self, msg: GameRobotHP):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()

        self.outpost_hp = msg.ally_outpost_hp
        self.base_hp = msg.ally_base_hp

        # Double vulnerability logic
        if self.trigger_state == RadarTriggerState.IDLE:
            if (
                self.radar_info_msg.double_vulnerability_count_remaining >= 2
                and self.radar_info_msg.is_double_vulnerability_active == 0
                and self.base_hp <= 3000
            ) or (
                self.radar_info_msg.double_vulnerability_count_remaining >= 1
                and self.radar_info_msg.is_double_vulnerability_active == 0
                and self.base_hp <= 2000
            ):
                self.get_logger().warning(
                    "[RefereeRos] Resetting double vulnerability count due to base hp."
                )
                self.request_count += 1
                self.trigger_state = RadarTriggerState.TRIGGERING

    def dart_status_cb(self, msg: DartInfo):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()

        self.dart_info.selected_target = msg.selected_target
        self.dart_info.recent_hit_target = msg.recent_hit_target
        self.dart_info.dart_remaining_time = msg.dart_remaining_time
        self.dart_info.accumulated_hit_count = msg.accumulated_hit_count

        # Double vulnerability logic
        self.dart_target = self.dart_info.selected_target
        if self.trigger_state == RadarTriggerState.IDLE:
            if (
                self.radar_info_msg.double_vulnerability_count_remaining > 0
                and self.radar_info_msg.is_double_vulnerability_active == 0
            ):
                if (self.last_dart_target in [0, 1, 2, 3]) and (self.dart_target == 4):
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

        self.last_dart_target = self.dart_target

    def radar_mark_progress_cb(self, msg: RadarMarkData):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()

        self.radar_mark_data_msg.e1_hero = msg.mark_progress[0]
        self.radar_mark_data_msg.e2_engineer = msg.mark_progress[1]
        self.radar_mark_data_msg.e3_infantry = msg.mark_progress[2]
        self.radar_mark_data_msg.e4_infantry = msg.mark_progress[3]
        self.radar_mark_data_msg.e6_aerial = msg.mark_progress[4]
        self.radar_mark_data_msg.e7_sentry = msg.mark_progress[5]
        self.radar_mark_data_msg.f1_hero = msg.mark_progress[6]
        self.radar_mark_data_msg.f2_engineer = msg.mark_progress[7]
        self.radar_mark_data_msg.f3_infantry = msg.mark_progress[8]
        self.radar_mark_data_msg.f4_infantry = msg.mark_progress[9]
        self.radar_mark_data_msg.f6_aerial = msg.mark_progress[10]
        self.radar_mark_data_msg.f7_sentry = msg.mark_progress[11]

    def radar_decision_cb(self, msg: RadarInfo):
        self.referee_connected_flag = True
        self.last_referee_msg_time = time.time()
        # Update self.radar_info_msg
        self.radar_info_msg.is_double_vulnerability_active = (
            msg.is_double_vulnerability_active
        )
        self.radar_info_msg.double_vulnerability_count_remaining = (
            msg.double_vulnerability_count_remaining
        )
        self.radar_info_msg.interference_difficulty_level = (
            msg.interference_difficulty_level
        )
        self.radar_info_msg.can_modify_password = msg.can_modify_password

    def sentry_info_cb(self, msg: SentryInfo):
        self.sentry_connected_flag = True
        self.last_sentry_msg_time = time.time()

        for i, target in enumerate(msg.f_target_pos):
            if (target.x == 0) and (target.y == 0):
                self.sentry_info_msg.f_target_pos[i].is_valid = False
            else:
                self.sentry_info_msg.f_target_pos[i].is_valid = True
            self.sentry_info_msg.f_target_pos[i].x = target.x
            self.sentry_info_msg.f_target_pos[i].y = target.y

    def enemy_aerial_dart_status_cb(self, msg: EnemyAerialDartStatus):
        self.last_enemy_aerial_dart_msg_time = time.time()

        self.enemy_aerial_dart_info.enemy_aerial_valid = msg.enemy_aerial_valid
        self.enemy_aerial_dart_info.enemy_aerial_x = msg.enemy_aerial_x
        self.enemy_aerial_dart_info.enemy_aerial_y = msg.enemy_aerial_y
        self.enemy_aerial_dart_info.enemy_aerial_z = msg.enemy_aerial_z
        self.enemy_aerial_dart_info.aerial_largest_cluster_size = (
            msg.aerial_largest_cluster_size
        )
        self.enemy_aerial_dart_info.aerial_total_clusters = msg.aerial_total_clusters
        self.enemy_aerial_dart_info.enemy_dart_gate_active = msg.enemy_dart_gate_active
        self.enemy_aerial_dart_info.dart_gate_cloud_size = msg.dart_gate_cloud_size

    def is_enemy_aerial_dart_connected(self):
        timeout_sec = self.get_parameter("perception.enemy_aerial_dart_timeout_sec").value
        return (time.time() - self.last_enemy_aerial_dart_msg_time) <= timeout_sec

    def _pack_multi_target_pos(self, source_msg):
        """Helper to pack target positions from a message object."""
        all_units_coords = [
            (source_msg.b1_hero_x, source_msg.b1_hero_y),
            (source_msg.b2_engineer_x, source_msg.b2_engineer_y),
            (source_msg.b3_infantry_x, source_msg.b3_infantry_y),
            (source_msg.b4_infantry_x, source_msg.b4_infantry_y),
            (source_msg.b6_aerial_x, source_msg.b6_aerial_y),
            (source_msg.b7_sentry_x, source_msg.b7_sentry_y),
            (source_msg.r1_hero_x, source_msg.r1_hero_y),
            (source_msg.r2_engineer_x, source_msg.r2_engineer_y),
            (source_msg.r3_infantry_x, source_msg.r3_infantry_y),
            (source_msg.r4_infantry_x, source_msg.r4_infantry_y),
            (source_msg.r6_aerial_x, source_msg.r6_aerial_y),
            (source_msg.r7_sentry_x, source_msg.r7_sentry_y),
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

    # Check connections
    def timer_callback(self):
        # 0.1s per loop
        now = time.time()
        if now - self.last_sentry_msg_time > 1.2:  # 1.2s timeout
            self.sentry_connected_flag = False
            for target_pos in self.sentry_info_msg.f_target_pos:
                target_pos.is_valid = False

        if now - self.last_referee_msg_time > 1.2:  # 1.2s timeout
            self.referee_connected_flag = False

        if not self.is_enemy_aerial_dart_connected():
            self.enemy_aerial_dart_info.enemy_aerial_valid = False
            self.enemy_aerial_dart_info.enemy_dart_gate_active = False
            self.enemy_aerial_dart_info.dart_gate_cloud_size = 0

        self.timer_cnt += 1
        if (
            self.timer_cnt % 3 == 0
            and self.trigger_state == RadarTriggerState.TRIGGERING
        ):
            self._trigger_double_vulnerability()
