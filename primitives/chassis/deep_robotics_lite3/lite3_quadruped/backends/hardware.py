"""Physical Lite3 motion-host backend."""

from __future__ import annotations

import logging
import socket
import struct
import threading
import time

from ..config import RuntimeConfig
from .base import Backend
from .protocol import State, decode, velocity_packets

log = logging.getLogger("lite3.hardware")

COMMANDS = {
    "stand": (0x21010202, 0, 0),
    "sit": (0x21010202, 0, 0),
    "zero": (0x21010C05, 0, 0),
    "init": (0x21010C03, 0, 0),
    "remote": (0x21010C02, 0, 1),
}
POSTURE_TIMEOUT = 8.0  # Below the 11-second Scene RPC deadline.
POSTURE_FRESHNESS = 0.25
HEARTBEAT = (0x21040001, 0, 0)


class HardwareBackend(Backend):
    name = "hardware"

    def __init__(self, config: RuntimeConfig):
        super().__init__(config)
        raw = config.raw
        self.target_ip = raw.get("target_ip")
        self.target_port = raw.get("target_port", 43893)
        self.local_port = raw.get("local_port", 43897)
        self.timeout = raw.get("cmd_timeout_s", 0.5)
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.receiver = None
        self.worker = None
        self.heartbeat = None
        self.lock = threading.Condition()
        self.closing = False
        self.state_frame_bytes = raw.get("state_frame_bytes", 212)
        self.state: State | None = None
        self.initial_stand_basic = raw.get("initial_stand_basic_state")
        self.initial_feedback = True
        self.initial_stand_ready = False
        self.stable_posture = None
        self.pending_posture = None
        self.last_state = float("-inf")
        self.last_velocity = None

    def prepare(self):
        if not self.target_ip:
            raise ValueError("hardware requires an explicit target_ip")
        self.receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.receiver.settimeout(0.1)
        self.receiver.bind((self.config.raw.get("local_ip", ""), self.local_port))
        self.worker = threading.Thread(target=self._receive, daemon=True)
        self.worker.start()

    def _receive(self):
        while not self.stop.is_set():
            try:
                packet, source = self.receiver.recvfrom(65535)
            except TimeoutError:
                continue
            if source[0] != self.target_ip:
                continue
            frame = decode(packet, self.state_frame_bytes)
            if frame is None:
                continue
            if isinstance(frame, State):
                self._record_state(frame)
            self.feedback.publish(frame)

    def _record_state(self, frame):
        with self.lock:
            now = time.monotonic()
            # Never re-arm the cold-start exception after a different state or a gap.
            consecutive = (
                self.state is not None and now - self.last_state <= POSTURE_FRESHNESS
            )
            # With no opt-in, tolerate transient zero reports but never toggle from them.
            if not frame.matches_initial_state(self.initial_stand_basic or 0) or (
                self.state is not None and not consecutive
            ):
                self.initial_feedback = False
            self.initial_stand_ready = (
                self.initial_feedback
                and consecutive
                and self.initial_stand_basic is not None
            )
            # Require two consecutive, fresh samples before toggling or confirming.
            self.stable_posture = None
            if (
                consecutive
                and frame.posture in ("sit", "stand")
                and self.state.posture == frame.posture
            ):
                self.stable_posture = frame.posture
                if self.pending_posture == frame.posture:
                    self.pending_posture = None
            self.state = frame
            self.last_state = now
            self.ready.set()
            self.lock.notify_all()

    def wait_ready(self):
        # A different ROS publisher must not unlock hardware initialization.
        return self.ready.wait(self.config.sentinel_timeout_s)

    def verify_activity(self):
        if not self.worker or not self.worker.is_alive():
            raise RuntimeError("motion receiver unavailable")
        if time.monotonic() - self.last_state > 1.0:
            raise RuntimeError("motion host feedback stale")

    def activate(self):
        self.verify_activity()
        self.heartbeat = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self.heartbeat.start()
        self._send_udp(COMMANDS["init"])
        time.sleep(2.0)
        self.verify_activity()

    def set_posture(self, posture):
        if posture not in COMMANDS:
            return False, f"unknown hardware posture '{posture}'"
        self.verify_activity()
        if posture in ("stand", "sit"):
            return self._toggle_posture(posture)
        self._send_udp(COMMANDS[posture])
        time.sleep(1.0)
        return True, f"hardware posture '{posture}' dispatched"

    def interrupt_posture(self):
        with self.lock:
            self.closing = True
            self.lock.notify_all()

    def _wait_for_initial_pose(self):
        # Allow transient startup feedback to settle, without queuing a command
        # across a loss of feedback, a different action or a shutdown.
        deadline = time.monotonic() + 1.0
        while not self.stable_posture and not self.initial_stand_ready:
            if not self.initial_feedback and self.state.posture not in ("sit", "stand"):
                return
            now = time.monotonic()
            until = min(deadline, self.last_state + POSTURE_FRESHNESS)
            if self.closing or now >= until:
                return
            self.lock.wait(until - now)

    def _toggle_posture(self, target):
        with self.lock:
            if self.pending_posture:
                return False, "previous posture change unconfirmed"
            if target == "stand" and self.initial_feedback:
                self._wait_for_initial_pose()
            if (
                self.closing
                or not self.state
                or time.monotonic() - self.last_state >= POSTURE_FRESHNESS
            ):
                return False, "posture feedback unavailable"
            if not self.stable_posture and not (
                target == "stand" and self.initial_stand_ready
            ):
                state = self.state
                return False, (
                    f"posture unavailable: basic={state.basic}, gait={state.gait}, "
                    f"motion={state.motion}, policy={state.policy}, "
                    f"zero_position_flag={state.zero_position_flag}, error={state.error_state}, "
                    f"initial_stand_basic_state={self.initial_stand_basic}"
                )
            if self.stable_posture == target:
                return True, f"already in posture '{target}'"
            # The host performs any required zeroing as part of the single stand.
            self.initial_feedback = self.initial_stand_ready = False
            self._send_udp(COMMANDS[target])
            # A timeout cannot tell us whether a toggle was lost or delayed.
            # Keep the interlock until the target is observed or we reactivate.
            self.pending_posture = target
            deadline = time.monotonic() + POSTURE_TIMEOUT
            while True:
                now = time.monotonic()
                if self.closing or now - self.last_state > POSTURE_FRESHNESS:
                    return False, "posture feedback lost"
                if now >= deadline:
                    return False, f"posture '{target}' confirmation timed out"
                if self.stable_posture == target:
                    return True, f"confirmed posture '{target}'"
                self.lock.wait(min(deadline, self.last_state + POSTURE_FRESHNESS) - now)

    def _send_udp(self, command):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(
                struct.pack("<III", *command), (self.target_ip, self.target_port)
            )

    def publish(self, twist):
        values = twist.linear.x, twist.linear.y, twist.angular.z
        with self.lock:
            if any(values):
                self.verify_activity()
                if not self._motion_allowed(time.monotonic()):
                    raise RuntimeError("Lite3 posture does not allow motion")
            self._velocity(*values)

    def _motion_allowed(self, now):
        return (
            not self.closing
            and now - self.last_state <= POSTURE_FRESHNESS
            and self.pending_posture is None
            and self.state is not None
            and self.state.can_move
        )

    def _velocity(self, x, y, yaw):
        packets = velocity_packets(x, y, yaw)
        if any((x, y, yaw)):
            self.last_velocity = time.monotonic()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for packet in packets:
                sock.sendto(packet, (self.target_ip, self.target_port))
        if not any((x, y, yaw)):
            self.last_velocity = None

    def _expire(self, now):
        with self.lock:
            if self.last_velocity is not None and (
                now - self.last_velocity >= self.timeout
                or not self._motion_allowed(now)
            ):
                self._velocity(0.0, 0.0, 0.0)

    def _heartbeat_loop(self):
        next_beat = 0.0
        while not self.stop.is_set():
            now = time.monotonic()
            try:
                self._expire(now)
                if now >= next_beat:
                    next_beat = now + 0.2
                    self._send_udp(HEARTBEAT)
            except OSError as error:
                log.warning("motion host send failed: %s", error)
            self.stop.wait(0.05)

    def shutdown(self):
        self.interrupt_posture()
        self.stop.set()
        for thread in (self.heartbeat, self.worker):
            if thread and thread.is_alive():
                thread.join(timeout=1.0)
        if self.receiver is not None:
            self.receiver.close()
        if any(
            thread and thread.is_alive() for thread in (self.worker, self.heartbeat)
        ):
            raise RuntimeError("hardware thread failed to exit")
