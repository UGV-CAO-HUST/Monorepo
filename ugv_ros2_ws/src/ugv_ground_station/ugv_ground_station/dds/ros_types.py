"""ROS 2 message layouts expressed as plain DDS types.

ROS 2 maps every message ``pkg/msg/Name`` to the DDS type ``pkg::msg::dds_::Name_``
and every topic ``/a/b`` to the DDS topic ``rt/a/b``. Declaring the same member
layout here lets this application talk to ROS 2 Jazzy nodes (Fast DDS or Cyclone
DDS) directly on the wire, without a ROS 2 installation.
"""
from dataclasses import dataclass, field

from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import array, float32, float64, int32, uint8, uint16, uint32


@dataclass
class Time(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: int32 = 0
    nanosec: uint32 = 0


@dataclass
class Header(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time = field(default_factory=Time)
    frame_id: str = ""


@dataclass
class Vector3(IdlStruct, typename="geometry_msgs::msg::dds_::Vector3_"):
    x: float64 = 0.
    y: float64 = 0.
    z: float64 = 0.


@dataclass
class Quaternion(IdlStruct, typename="geometry_msgs::msg::dds_::Quaternion_"):
    x: float64 = 0.
    y: float64 = 0.
    z: float64 = 0.
    w: float64 = 1.


def _covariance():
    return [0.] * 9


@dataclass
class Imu(IdlStruct, typename="sensor_msgs::msg::dds_::Imu_"):
    header: Header = field(default_factory=Header)
    orientation: Quaternion = field(default_factory=Quaternion)
    orientation_covariance: array[float64, 9] = field(default_factory=_covariance)
    angular_velocity: Vector3 = field(default_factory=Vector3)
    angular_velocity_covariance: array[float64, 9] = field(default_factory=_covariance)
    linear_acceleration: Vector3 = field(default_factory=Vector3)
    linear_acceleration_covariance: array[float64, 9] = field(default_factory=_covariance)


@dataclass
class TeleopCommand(IdlStruct, typename="ugv_interfaces::msg::dds_::TeleopCommand_"):
    header: Header = field(default_factory=Header)
    source_id: array[uint8, 16] = field(default_factory=lambda: [0] * 16)
    throttle: float32 = 0.
    steering: float32 = 0.
    enabled: bool = False
    emergency_stop: bool = False
    reset_stop: bool = False


@dataclass
class ActuatorStatus(IdlStruct, typename="ugv_interfaces::msg::dds_::ActuatorStatus_"):
    stamp: Time = field(default_factory=Time)
    throttle: float32 = 0.
    steering: float32 = 0.
    esc_pwm_us: uint16 = 0
    steering_pwm_us: uint16 = 0
    calibrated: bool = False
    armed: bool = False
    emergency_stop: bool = False
    watchdog: bool = False


def ros_topic(name):
    """``/imu/data_raw`` -> ``rt/imu/data_raw`` (ROS 2 topic name mangling)."""
    return "rt/" + name.lstrip("/")


def time_from_ns(ns):
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)
