import threading
import time
from enum import Enum
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from dataclasses import dataclass

# Placeholder for ROS messages
# User should ensure these messages are defined in interfaces/msg
# and the package is built and sourced.
try:
    from interfaces.msg import (
        RobotStatus,
        DartStatus,
        RadarMarkProgress,
        RadarDecision,
        SentryInfo,
        RadarSentryCmd,
        RadarClientCmd,
        RadarDecisionCmd
    )
except ImportError:
    # Fallback or warning
    RobotStatus = None
    DartStatus = None
    RadarMarkProgress = None
    RadarDecision = None
    SentryInfo = None
    RadarSentryCmd = None
    RadarClientCmd = None
    RadarDecisionCmd = None


class FACTION(Enum):
    RED = 0
    BLUE = 1
    UNKONWN = 2 # Keep typo for compatibility


class RadarTriggerState(Enum):
    IDLE = 0
    TRIGGERING = 1

# --- Data Structures (Decoupled from serial_protocol.py) ---
# These classes mimic the structure of serial_protocol classes but without ctypes/packing logic.
# They are used to hold data internally and interface with MainEventLoop.

class Radar2SentryMessage:
    def __init__(self, is_blue=True, **kwargs):
        self.hero_x = kwargs.get('hero_x', 0.0)
        self.hero_y = kwargs.get('hero_y', 0.0)
        self.engineer_x = kwargs.get('engineer_x', 0.0)
        self.engineer_y = kwargs.get('engineer_y', 0.0)
        self.standard_3_x = kwargs.get('standard_3_x', 0.0)
        self.standard_3_y = kwargs.get('standard_3_y', 0.0)
        self.standard_4_x = kwargs.get('standard_4_x', 0.0)
        self.standard_4_y = kwargs.get('standard_4_y', 0.0)
        self.sentry_x = kwargs.get('sentry_x', 0.0)
        self.sentry_y = kwargs.get('sentry_y', 0.0)
        self.suggested_target = kwargs.get('suggested_target', 0)
        self.flags = kwargs.get('flags', 0)
        # Compatibility fields
        self.is_blue = is_blue

    def pack(self):
        # ROS implementation does not need packing bytes.
        # This method exists for compatibility if called.
        return b''

class Radar2ClientMessage:
    def __init__(self, **kwargs):
        self.hero_x = kwargs.get('hero_x', 0)
        self.hero_y = kwargs.get('hero_y', 0)
        self.engineer_x = kwargs.get('engineer_x', 0)
        self.engineer_y = kwargs.get('engineer_y', 0)
        self.standard_3_x = kwargs.get('standard_3_x', 0)
        self.standard_3_y = kwargs.get('standard_3_y', 0)
        self.standard_4_x = kwargs.get('standard_4_x', 0)
        self.standard_4_y = kwargs.get('standard_4_y', 0)
        self.standard_5_x = kwargs.get('standard_5_x', 0)
        self.standard_5_y = kwargs.get('standard_5_y', 0)
        self.sentry_x = kwargs.get('sentry_x', 0)
        self.sentry_y = kwargs.get('sentry_y', 0)

    def pack(self):
        return b''

class Sentry2RadarMessage:
    def __init__(self, is_blue=True, **kwargs):
        self.hero_x = kwargs.get('hero_x', 0.0)
        self.hero_y = kwargs.get('hero_y', 0.0)
        self.engineer_x = kwargs.get('engineer_x', 0.0)
        self.engineer_y = kwargs.get('engineer_y', 0.0)
        self.standard_3_x = kwargs.get('standard_3_x', 0.0)
        self.standard_3_y = kwargs.get('standard_3_y', 0.0)
        self.standard_4_x = kwargs.get('standard_4_x', 0.0)
        self.standard_4_y = kwargs.get('standard_4_y', 0.0)
        self.sentry_x = kwargs.get('sentry_x', 0.0)
        self.sentry_y = kwargs.get('sentry_y', 0.0)
        self.flag = kwargs.get('flag', 0)
        self.is_blue = is_blue

    @classmethod
    def from_bytes(cls, data):
        # Not used in ROS mode
        return cls()

class DartStatusMessage:
    def __init__(self, **kwargs):
        self.dart_remaining_time = kwargs.get('dart_remaining_time', 0)
        self.recent_hit_target = kwargs.get('recent_hit_target', 0)
        self.accumulated_hit_count = kwargs.get('accumulated_hit_count', 0)
        self.selected_target = kwargs.get('selected_target', 0)
        self.reserve = kwargs.get('reserve', 0)

    @classmethod
    def from_bytes(cls, data):
        return cls()

class RadarMarkMessage:
    def __init__(self, **kwargs):
        self.enemy_hero = kwargs.get('enemy_hero', 0)
        self.enemy_engineer = kwargs.get('enemy_engineer', 0)
        self.enemy_standard_3 = kwargs.get('enemy_standard_3', 0)
        self.enemy_standard_4 = kwargs.get('enemy_standard_4', 0)
        self.enemy_sentry = kwargs.get('enemy_sentry', 0)

    @classmethod
    def from_bytes(cls, data):
        return cls()

class RadarInfoMessage:
    def __init__(self, **kwargs):
        self.double_vulnerability_count = kwargs.get('double_vulnerability_count', 0)
        self.is_double_vulnerability = kwargs.get('is_double_vulnerability', 0)

    @classmethod
    def from_bytes(cls, data):
        return cls()

class RadarDecisionMessage:
    def __init__(self, is_blue=True, **kwargs):
        self.radar_cmd = kwargs.get('radar_cmd', 0)
        self.is_blue = is_blue

    def pack(self):
        return b''

class RobotStatusMessage:
    def __init__(self, **kwargs):
        self.robot_id = kwargs.get('robot_id', 0)
        self.robot_level = kwargs.get('robot_level', 0)
        self.current_hp = kwargs.get('current_hp', 0)
        self.max_hp = kwargs.get('max_hp', 0)
        self.shooter_barrel_cooling_value = kwargs.get('shooter_barrel_cooling_value', 0)
        self.shooter_barrel_heat_limit = kwargs.get('shooter_barrel_heat_limit', 0)
        self.chassis_power_limit = kwargs.get('chassis_power_limit', 0)
        self.power_management_gimbal_output = kwargs.get('power_management_gimbal_output', 0)
        self.power_management_chassis_output = kwargs.get('power_management_chassis_output', 0)
        self.power_management_shooter_output = kwargs.get('power_management_shooter_output', 0)

    @classmethod
    def from_bytes(cls, data):
        return cls()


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
        self.declare_parameter("referee.topic_radar_mark", "/referee/radar_mark_progress")
        self.declare_parameter("referee.topic_radar_decision", "/referee/radar_decision")
        self.declare_parameter("referee.topic_sentry_info", "/referee/sentry_info")
        
        self.declare_parameter("referee.topic_radar_sentry_cmd", "/referee/radar_sentry_cmd")
        self.declare_parameter("referee.topic_radar_client_cmd", "/referee/radar_client_cmd")
        self.declare_parameter("referee.topic_radar_decision_cmd", "/referee/radar_decision_cmd")

        # Status flags
        self.is_sentry_connected = False
        self.sentry_disconnect_counter = 0
        self.faction = FACTION.UNKONWN
        self.sentry_received_flag = False

        # Data containers
        self.radar2sentry_msg = Radar2SentryMessage(
            is_blue=False,
            hero_x=-8888, hero_y=-8888,
            engineer_x=-8888, engineer_y=-8888,
            standard_3_x=-8888, standard_3_y=-8888,
            standard_4_x=-8888, standard_4_y=-8888,
            sentry_x=-8888, sentry_y=-8888,
            suggested_target=0, flags=0
        )

        self.radar2client_msg = Radar2ClientMessage(
            hero_x=0, hero_y=0,
            engineer_x=0, engineer_y=0,
            standard_3_x=0, standard_3_y=0,
            standard_4_x=0, standard_4_y=0,
            standard_5_x=0, standard_5_y=0,
            sentry_x=0, sentry_y=0
        )

        self.sentry2radar_msg = Sentry2RadarMessage(is_blue=False)

        self.dart_info = DartStatusMessage(
            dart_remaining_time=0,
            recent_hit_target=0,
            accumulated_hit_count=0,
            selected_target=0,
            reserve=0
        )

        self.radar_mark_progress_msg = RadarMarkMessage()
        self.radar_info_msg = RadarInfoMessage()

        # Logic state
        self.target = 0
        self.last_target = 0
        self.target_3_counter = 0
        self.target_3_fixed = False
        self.double_vulnerability_count = 0
        self.is_double_vulnerability = 0
        self.request_count = 0
        self.trigger_state = RadarTriggerState.IDLE

        # Subscribers
        if RobotStatus:
            self.create_subscription(
                RobotStatus, 
                self.get_parameter("referee.topic_robot_status").value, 
                self.robot_status_cb, 10
            )
        if DartStatus:
            self.create_subscription(
                DartStatus, 
                self.get_parameter("referee.topic_dart_status").value, 
                self.dart_status_cb, 10
            )
        if RadarMarkProgress:
            self.create_subscription(
                RadarMarkProgress, 
                self.get_parameter("referee.topic_radar_mark").value, 
                self.radar_mark_cb, 10
            )
        if RadarDecision:
            self.create_subscription(
                RadarDecision, 
                self.get_parameter("referee.topic_radar_decision").value, 
                self.radar_decision_cb, 10
            )
        if SentryInfo:
            self.create_subscription(
                SentryInfo, 
                self.get_parameter("referee.topic_sentry_info").value, 
                self.sentry_info_cb, 10
            )

        # Publishers
        self.pub_sentry_cmd = None
        self.pub_client_cmd = None
        self.pub_decision_cmd = None

        if RadarSentryCmd:
            self.pub_sentry_cmd = self.create_publisher(
                RadarSentryCmd, 
                self.get_parameter("referee.topic_radar_sentry_cmd").value, 10
            )
        if RadarClientCmd:
            self.pub_client_cmd = self.create_publisher(
                RadarClientCmd, 
                self.get_parameter("referee.topic_radar_client_cmd").value, 10
            )
        if RadarDecisionCmd:
            self.pub_decision_cmd = self.create_publisher(
                RadarDecisionCmd, 
                self.get_parameter("referee.topic_radar_decision_cmd").value, 10
            )

        # Timer for main loop (replacing message_daemon)
        self.create_timer(0.08, self.timer_callback)
        self.radar2xx_counter = 0

    def start(self):
        # In ROS 2, the node should be spun by an executor.
        # If this class is used as a replacement for RefereeCommManager,
        # ensure that rclpy.spin(self) or executor.add_node(self) is called elsewhere.
        return True

    def close(self):
        pass

    def get_faction(self):
        return self.faction
    
    def pack_radar_decision_message(self) -> RadarDecisionMessage:
        """打包雷达决策信息"""
        return RadarDecisionMessage(
            is_blue=self.faction == FACTION.BLUE, radar_cmd=self.request_count
        )

    # Callbacks
    def robot_status_cb(self, msg):
        # Assuming msg has fields matching RobotStatusMessage or we map them
        # For now, just update faction logic
        if hasattr(msg, 'robot_id'):
            if msg.robot_id < 100:
                self.faction = FACTION.RED
            else:
                self.faction = FACTION.BLUE

    def dart_status_cb(self, msg):
        # Map msg fields to self.dart_info
        # self.dart_info.selected_target = msg.selected_target
        # ...
        if hasattr(msg, 'selected_target'):
            self.target = msg.selected_target
            # Update other fields if needed

    def radar_mark_cb(self, msg):
        # Update self.radar_mark_progress_msg
        pass

    def radar_decision_cb(self, msg):
        # Update self.radar_info_msg
        if hasattr(msg, 'is_double_vulnerability'):
            self.is_double_vulnerability = msg.is_double_vulnerability
        if hasattr(msg, 'double_vulnerability_count'):
            self.double_vulnerability_count = msg.double_vulnerability_count

    def sentry_info_cb(self, msg):
        self.is_sentry_connected = True
        self.sentry_disconnect_counter = 0
        # Update self.sentry2radar_msg
        if hasattr(msg, 'flag'):
            self.sentry_received_flag = bool(msg.flag)

    # Main Loop
    def timer_callback(self):
        self.sentry_disconnect_counter += 1
        if self.sentry_disconnect_counter > 3: # 3 * 0.08s = 0.24s? Original was loop count.
            # Original loop sleep 0.08s. 3 ticks is ~0.24s.
            self.is_sentry_connected = False
            self.sentry_disconnect_counter = 0
        
        self.radar2xx_counter += 1
        
        if self.radar2xx_counter % 10 == 0:
            # Send to Sentry
            if self.pub_sentry_cmd:
                msg = RadarSentryCmd()
                # Fill msg from self.radar2sentry_msg
                # ...
                self.pub_sentry_cmd.publish(msg)
        
        elif self.radar2xx_counter % 10 == 5:
            # Double vulnerability logic
            if self.trigger_state == RadarTriggerState.IDLE:
                if self.double_vulnerability_count > 0 and self.is_double_vulnerability == 0:
                    if (self.last_target in [0, 1, 2]) and (self.target == 3):
                        self.target_3_counter += 1
                        self.target_3_fixed = True
                    elif self.target in [0, 1, 2]:
                        self.target_3_counter = 0
                        self.target_3_fixed = False
                    
                    if self.target_3_fixed and self.target_3_counter >= 1:
                        self.get_logger().warning("[RefereeRos] Triggering double vulnerability.")
                        self.request_count += 1
                        self.trigger_state = RadarTriggerState.TRIGGERING
            else:
                # Triggering
                if self.pub_decision_cmd:
                    msg = RadarDecisionCmd()
                    msg.is_blue = (self.faction == FACTION.BLUE)
                    msg.radar_cmd = self.request_count
                    self.pub_decision_cmd.publish(msg)
                
                if self.is_double_vulnerability == 1 or self.double_vulnerability_count == 0:
                    self.trigger_state = RadarTriggerState.IDLE
                    self.get_logger().warning("[RefereeRos] Double vulnerability triggered/reset.")
                    self.target_3_counter = 0
                    self.target_3_fixed = False
            
            self.last_target = self.target
        
        else:
            # Send to Client
            if self.pub_client_cmd:
                msg = RadarClientCmd()
                # Fill msg from self.radar2client_msg
                # ...
                self.pub_client_cmd.publish(msg)
