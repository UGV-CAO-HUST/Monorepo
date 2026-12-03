"""A very small single-threaded stand-in for an rclpy node, built on Cyclone DDS.

Callbacks for subscriptions and timers all run on one worker thread, which keeps
the same threading model the ROS build has with ``SingleThreadedExecutor``.
"""
import os
import threading
import time

from cyclonedds.core import GuardCondition, Policy, Qos, ReadCondition, SampleState, ViewState, InstanceState, WaitSet
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.pub import DataWriter
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from cyclonedds.util import duration

from .ros_types import ros_topic


def best_effort(depth):
    return Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(depth), Policy.Durability.Volatile)


# rclpy.qos.qos_profile_sensor_data
SENSOR_DATA = best_effort(5)


def domain_config(interface=None, peers=()):
    """Cyclone XML for a chosen network interface and/or unicast peers."""
    parts = ["<CycloneDDS><Domain id='any'>"]
    if interface:
        parts.append(f"<General><Interfaces><NetworkInterface name='{interface}' /></Interfaces></General>")
    if peers:
        parts.append("<Discovery><ParticipantIndex>auto</ParticipantIndex><Peers>")
        parts.extend(f"<Peer address='{p}'/>" for p in peers)
        parts.append("</Peers></Discovery>")
    parts.append("</Domain></CycloneDDS>")
    return "".join(parts)


class DdsNode:
    def __init__(self, domain_id=None, interface=None, peers=()):
        if domain_id is None:
            domain_id = int(os.getenv("ROS_DOMAIN_ID", "0") or 0)
        self.domain_id = domain_id
        self._domain = None
        if interface or peers:
            self._domain = Domain(domain_id, domain_config(interface, peers))
        self.participant = DomainParticipant(domain_id)
        self._topics = {}
        self._readers = {}
        self._timers = []
        self._lock = threading.Lock()
        self.waitset = WaitSet(self.participant)
        self._wake = GuardCondition(self.participant)
        self.waitset.attach(self._wake)
        self._stop = threading.Event()
        self._thread = None
        self.failure = None

    def _topic(self, cls, name):
        key = ros_topic(name)
        if key not in self._topics:
            self._topics[key] = Topic(self.participant, key, cls)
        return self._topics[key]

    def create_subscription(self, cls, name, callback, qos):
        reader = DataReader(self.participant, self._topic(cls, name), qos=qos)
        condition = ReadCondition(reader, SampleState.Any | ViewState.Any | InstanceState.Any)
        self.waitset.attach(condition)
        self._readers[condition] = (reader, callback)
        return reader

    def create_publisher(self, cls, name, qos):
        return DataWriter(self.participant, self._topic(cls, name), qos=qos)

    def create_timer(self, period, callback):
        with self._lock:
            self._timers.append([time.monotonic() + period, period, callback])

    @staticmethod
    def now_ns():
        return time.time_ns()

    def spin(self):
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                due = [t for t in self._timers if t[0] <= now]
                for t in due:
                    t[0] += t[1]
                    if t[0] < now:          # fell behind: skip, do not burst
                        t[0] = now + t[1]
                deadline = min((t[0] for t in self._timers), default=now + .1)
            for _, _, callback in due:
                callback()
            for condition, (reader, callback) in self._readers.items():
                if condition.triggered:
                    for sample in reader.take(N=64):
                        if sample.sample_info.valid_data:
                            callback(sample)
            wait = max(0., deadline - time.monotonic())
            if wait:
                self.waitset.wait(duration(seconds=min(wait, .1)))

    def start(self):
        def run():
            try:
                self.spin()
            except Exception as exc:  # surfaced by the GUI watchdog
                self.failure = exc
        self._thread = threading.Thread(target=run, name="dds-executor", daemon=True)
        self._thread.start()

    def alive(self):
        return self._thread is not None and self._thread.is_alive()

    def shutdown(self):
        self._stop.set()
        self._wake.set(True)
        if self._thread is not None:
            self._thread.join(timeout=2)
