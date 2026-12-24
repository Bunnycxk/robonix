from __future__ import annotations

import os
import struct
import subprocess
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

from lite3_quadruped.backends import create_backend
from lite3_quadruped.backends.hardware import COMMANDS, HEARTBEAT, HardwareBackend
from lite3_quadruped.backends.protocol import decode
from lite3_quadruped.backends.simulation import SimulationBackend
from lite3_quadruped.config import ConfigError, parse_config


def report(basic, gait=0, motion=0, policy=None, zeroed=False, error=0):
    length = 212 if policy is None else 220
    packet = bytearray(length)
    struct.pack_into("<IIIii", packet, 0, 2305, length - 12, 1, basic, gait)
    if policy is not None:
        struct.pack_into("<i", packet, 20, policy)
    struct.pack_into("<Ii", packet, length - 40, error, motion)
    packet[length - 19] = int(zeroed)
    return decode(packet, length)


class ConfigTests(unittest.TestCase):
    def test_hardware_is_backward_compatible_default(self):
        with patch.dict(os.environ, {}, clear=True):
            config = parse_config({})
        self.assertEqual(config.backend, "hardware")
        self.assertEqual(config.odom_topic, "/odom")

    def test_simulation_defaults_to_standard_odom(self):
        with patch.dict(os.environ, {}, clear=True):
            config = parse_config({"backend": "simulation"})
        self.assertEqual(config.backend, "simulation")
        self.assertEqual(config.odom_topic, "/odom")

    def test_simulation_rejects_every_hardware_network_key(self):
        for key in ("target_ip", "target_port", "local_port", "app_port"):
            with (
                self.subTest(key=key),
                patch.dict(os.environ, {}, clear=True),
                self.assertRaisesRegex(ConfigError, key),
            ):
                parse_config({"backend": "simulation", key: "unsafe"})

    def test_environment_can_select_backend(self):
        with patch.dict(os.environ, {"LITE3_BACKEND": "simulation"}, clear=True):
            config = parse_config({})
        self.assertEqual(config.backend, "simulation")


class BackendTests(unittest.TestCase):
    def simulation(self) -> SimulationBackend:
        config = parse_config(
            {
                "backend": "simulation",
                "sentinel_timeout_s": 1.0,
            }
        )
        backend = create_backend(config)
        self.assertIsInstance(backend, SimulationBackend)
        return backend

    @patch.object(SimulationBackend, "_trigger", return_value=(True, "accepted"))
    def test_simulation_postures_map_to_services(self, run):
        backend = self.simulation()
        expected = {
            "stand": "/lite3_sim/stand",
            "sit": "/lite3_sim/lie_down",
            "reset": "/lite3_sim/reset",
            "emergency_stop": "/lite3_sim/emergency_stop",
        }
        for posture, service in expected.items():
            with self.subTest(posture=posture):
                success, _ = backend.set_posture(posture)
                self.assertTrue(success)
                run.assert_called_with(service)

    @patch("lite3_quadruped.backends.simulation.subprocess.run")
    def test_simulation_discovery_checks_topic_type(self, run):
        run.return_value = subprocess.CompletedProcess(
            [], 0, "nav_msgs/msg/Odometry\n", ""
        )
        backend = self.simulation()
        topic = backend.required_topics()[1]
        self.assertTrue(backend.wait_for_topic(topic))
        self.assertEqual(run.call_args.args[0], ["ros2", "topic", "type", "/odom"])

    @patch("lite3_quadruped.backends.simulation.subprocess.run")
    def test_simulation_sentinel_reads_each_required_topic(self, run):
        run.return_value = subprocess.CompletedProcess([], 0, "message", "")
        backend = self.simulation()
        backend.verify_activity()
        topics = [call.args[0][4] for call in run.call_args_list]
        self.assertEqual(topics, ["/clock", "/odom", "/joint_states"])

    def test_hardware_keeps_manifest_network_values(self):
        config = parse_config(
            {
                "backend": "hardware",
                "target_ip": "192.0.2.10",
                "target_port": 1234,
            }
        )
        backend = create_backend(config)
        self.assertIsInstance(backend, HardwareBackend)
        self.assertEqual(backend.target_ip, "192.0.2.10")
        self.assertEqual(backend.target_port, 1234)

    def hardware(self, **options):
        return create_backend(
            parse_config(
                {
                    "backend": "hardware",
                    "target_ip": "192.0.2.30",
                    "target_port": 4321,
                    **options,
                }
            )
        )

    def test_no_default_hardware_endpoint(self):
        with self.assertRaisesRegex(ValueError, "target_ip"):
            create_backend(parse_config({})).prepare()

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    @patch("lite3_quadruped.backends.hardware.threading.Thread")
    def test_hardware_waits_for_own_state(self, thread, socket):
        backend = self.hardware()
        backend.prepare()
        socket.return_value.bind.assert_called_once_with(("", 43897))
        socket.return_value.settimeout.assert_called_once_with(0.1)
        with self.assertRaises(RuntimeError):
            backend.verify_activity()
        thread.return_value.is_alive.return_value = False
        backend.shutdown()
        socket.return_value.close.assert_called_once()

    @patch("lite3_quadruped.backends.hardware.time.sleep")
    @patch("lite3_quadruped.backends.hardware.threading.Thread")
    def test_hardware_activate_starts_heartbeat_and_sends_init(self, thread, sleep):
        backend = self.hardware()
        with (
            patch.object(backend, "verify_activity"),
            patch.object(backend, "_send_udp") as send,
        ):
            backend.activate()
        thread.return_value.start.assert_called_once_with()
        send.assert_called_once_with(COMMANDS["init"])
        sleep.assert_called_once_with(2.0)

    def with_pose(self, state):
        backend = self.hardware()
        backend.worker = MagicMock()
        backend._record_state(state)
        backend._record_state(state)
        return backend

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    def test_hardware_posture_uses_configured_motion_host(self, socket):
        backend = self.with_pose(report(1))
        self.assertEqual(COMMANDS["stand"], COMMANDS["sit"])
        for target, sequence in (("stand", [4, 5, 6, 6]), ("sit", [7, 1, 1])):
            frames = iter(sequence)
            with patch.object(
                backend.lock,
                "wait",
                side_effect=lambda _, frames=frames: backend._record_state(
                    report(next(frames))
                ),
            ) as wait:
                self.assertTrue(backend.set_posture(target)[0])
                self.assertEqual(wait.call_count, len(sequence))
                self.assertTrue(backend.set_posture(target)[0])
            socket.return_value.__enter__.return_value.sendto.assert_called_once_with(
                struct.pack("<III", *COMMANDS[target]), ("192.0.2.30", 4321)
            )
            socket.reset_mock()
        self.assertFalse(backend.set_posture("unsupported")[0])

    def test_first_stand_lets_host_zero_without_second_toggle(self):
        for policy in (None, 0):
            backend = self.hardware(allow_initial_stand_from_zero_state=True)
            backend.worker = MagicMock()
            backend._record_state(report(0, policy=policy))
            frames = iter([0, 17, 17, 1, 1, 4, 5, 6, 6])
            with (
                patch.object(backend, "_send_udp") as send,
                patch.object(
                    backend.lock,
                    "wait",
                    side_effect=lambda _, b=backend, f=frames, p=policy: (
                        b._record_state(report(next(f), policy=p))
                    ),
                ),
            ):
                self.assertFalse(backend.set_posture("sit")[0])
                self.assertTrue(backend.set_posture("stand")[0])
                self.assertTrue(backend.set_posture("stand")[0])
                send.assert_called_once_with(COMMANDS["stand"])

    def test_explicit_98_stand_after_sustained_initial_reports(self):
        for policy in (None, 0):
            backend = self.hardware(initial_stand_basic_state=98)
            backend.worker = MagicMock()
            state = report(98, policy=policy)
            self.assertEqual(state.posture, "unknown")
            self.assertFalse(state.can_move)
            for _ in range(5932):
                backend._record_state(state)
            frames = iter([17, 1, 1, 4, 5, 6, 6])
            with (
                patch.object(backend, "_send_udp") as send,
                patch.object(
                    backend.lock,
                    "wait",
                    side_effect=lambda _, b=backend, f=frames, p=policy: (
                        b._record_state(report(next(f), policy=p))
                    ),
                ),
            ):
                self.assertFalse(backend.set_posture("sit")[0])
                self.assertTrue(backend.set_posture("stand")[0])
                self.assertTrue(backend.set_posture("stand")[0])
                send.assert_called_once_with(COMMANDS["stand"])

    def test_98_is_not_authorized_by_default_or_legacy_flag(self):
        for options in (
            {},
            {"allow_initial_stand_from_zero_state": True},
            {"initial_stand_basic_state": 0},
        ):
            backend = self.hardware(**options)
            backend.worker = MagicMock()
            backend._record_state(report(98))
            backend._record_state(report(98))
            with patch.object(backend, "_send_udp") as send:
                self.assertFalse(backend.set_posture("stand")[0])
                send.assert_not_called()

    def test_98_disarmed_on_different_or_unsafe_feedback(self):
        for state in (
            report(0),
            report(8),
            report(98, gait=1),
            report(98, motion=1),
            report(98, zeroed=True),
            report(98, policy=18),
            report(98, error=1),
        ):
            backend = self.hardware(initial_stand_basic_state=98)
            backend.worker = MagicMock()
            for frame in (report(98), state, report(98), report(98)):
                backend._record_state(frame)
            with patch.object(backend, "_send_udp") as send:
                self.assertFalse(backend.set_posture("stand")[0])
                send.assert_not_called()

    def test_default_startup_waits_for_sitting_before_one_toggle(self):
        backend = self.with_pose(report(0))
        frames = iter([1, 1, 17, 4, 5, 6, 6])
        with (
            patch.object(backend, "_send_udp") as send,
            patch.object(
                backend.lock,
                "wait",
                side_effect=lambda _: backend._record_state(report(next(frames))),
            ),
        ):
            self.assertTrue(backend.set_posture("stand")[0])
            send.assert_called_once_with(COMMANDS["stand"])

    def test_unconfirmed_startup_does_not_toggle(self):
        backend = self.with_pose(report(0))
        with patch.object(backend, "_send_udp") as send:
            self.assertFalse(backend.set_posture("stand")[0])
            send.assert_not_called()

    def test_initial_stand_timeout_never_retries_from_intermediate_sit(self):
        backend = self.hardware(allow_initial_stand_from_zero_state=True)
        backend.worker = MagicMock()
        for _ in range(2):
            backend._record_state(report(0))
        with (
            patch.object(backend, "_send_udp") as send,
            patch("lite3_quadruped.backends.hardware.POSTURE_TIMEOUT", 0),
        ):
            self.assertFalse(backend.set_posture("stand")[0])
            for basic in (17, 1, 1):
                backend._record_state(report(basic))
            self.assertFalse(backend.set_posture("stand")[0])
            send.assert_called_once_with(COMMANDS["stand"])

    def test_cold_start_exception_does_not_rearm(self):
        for state in (
            report(8),
            report(6),
            report(0, zeroed=True),
            report(0, policy=18),
            report(0, motion=1),
        ):
            backend = self.hardware(allow_initial_stand_from_zero_state=True)
            backend.worker = MagicMock()
            backend._record_state(state)
            backend._record_state(report(0))
            backend._record_state(report(0))
            with patch.object(backend, "_send_udp") as send:
                self.assertFalse(backend.set_posture("stand")[0])
                send.assert_not_called()

    def test_initial_state_separated_by_feedback_gap_is_not_ready(self):
        backend = self.hardware(allow_initial_stand_from_zero_state=True)
        backend.worker = MagicMock()
        backend._record_state(report(0))
        backend.last_state -= 0.4
        backend._record_state(report(0))
        backend._record_state(report(0))
        with patch.object(backend, "_send_udp") as send:
            self.assertFalse(backend.set_posture("stand")[0])
            send.assert_not_called()

    def test_external_posture_change_and_freshness(self):
        backend = self.with_pose(report(6, 13))
        with patch.object(backend, "_send_udp") as send:
            self.assertTrue(backend.set_posture("stand")[0])
            backend._record_state(report(1))
            self.assertFalse(backend.set_posture("stand")[0])
            backend._record_state(report(1))
            self.assertTrue(backend.set_posture("sit")[0])
            backend.last_state = time.monotonic() - 0.4
            self.assertFalse(backend.set_posture("sit")[0])
            send.assert_not_called()

    def test_unsafe_and_busy_states_never_toggle(self):
        for state in (
            report(1, 0, 11),
            report(1, 2),
            report(6, 0, 1),
            report(6, 0, 4),
            report(6, 99),
            report(16, 0, 1, 18),
            *(report(i) for i in (4, 5, 7, 8, 9, 11, 17, 99)),
        ):
            backend = self.with_pose(state)
            with patch.object(backend, "_send_udp") as send:
                for target in ("stand", "sit"):
                    self.assertFalse(backend.set_posture(target)[0])
                send.assert_not_called()

    def test_confirmation_timeout_blocks_duplicate_until_late_feedback(self):
        backend = self.with_pose(report(1))
        with (
            patch.object(backend, "_send_udp") as send,
            patch("lite3_quadruped.backends.hardware.POSTURE_TIMEOUT", 0),
        ):
            self.assertIn("timed out", backend.set_posture("stand")[1])
            self.assertFalse(backend.set_posture("stand")[0])
            backend._record_state(report(6))
            backend._record_state(report(6))
            self.assertTrue(backend.set_posture("stand")[0])
            send.assert_called_once()

    def test_interrupt_waiting_posture(self):
        backend = self.with_pose(report(6))
        sent = threading.Event()
        results = []
        with patch.object(backend, "_send_udp", side_effect=lambda _: sent.set()):
            thread = threading.Thread(
                target=lambda: results.append(backend.set_posture("sit"))
            )
            thread.start()
            self.assertTrue(sent.wait(1))
            backend.interrupt_posture()
            thread.join(1)
            self.assertFalse(thread.is_alive())
            self.assertFalse(results[0][0])

    def test_confirmation_loses_feedback(self):
        backend = self.with_pose(report(6))
        with (
            patch.object(backend, "_send_udp") as send,
            patch.object(
                backend.lock,
                "wait",
                side_effect=lambda _: setattr(backend, "last_state", -float("inf")),
            ),
        ):
            self.assertIn("lost", backend.set_posture("sit")[1])
            send.assert_called_once()

    def test_posture_interlock_and_zero_velocity(self):
        backend = self.with_pose(report(6, 2, 1))
        twist = MagicMock()
        twist.linear.x, twist.linear.y, twist.angular.z = 0.1, 0.0, 0.0
        with patch.object(backend, "_velocity") as velocity:
            backend.publish(twist)
            backend.last_velocity = time.monotonic()
            backend._record_state(report(7))
            backend._expire(time.monotonic())
            velocity.assert_called_with(0, 0, 0)
            with self.assertRaises(RuntimeError):
                backend.publish(twist)
            twist.linear.x = 0
            backend.publish(twist)
            self.assertEqual(velocity.call_count, 3)

    def test_ai_policy_interlock(self):
        for policy in (None, 0, 16, 18, 20, 99):
            state = report(16, 0, 1, policy)
            self.assertEqual(state.policy, policy)
            self.assertEqual(state.can_move, policy in (0, 20))

    def test_heartbeat_and_expiry(self):
        backend = self.hardware()
        backend.stop = MagicMock()
        backend.stop.is_set.side_effect = [False, True]
        backend.last_velocity = 1.0
        backend.last_state = 1.5
        with (
            patch.object(backend, "_send_udp") as send,
            patch.object(backend, "_velocity") as stop,
            patch("time.monotonic", return_value=1.51),
        ):
            backend._heartbeat_loop()
        send.assert_called_once_with(HEARTBEAT)
        stop.assert_called_once_with(0.0, 0.0, 0.0)

    def test_reject_unrelated_source_and_short_frames(self):
        backend = self.hardware()
        backend.receiver = MagicMock()
        backend.feedback = MagicMock()
        frames = [(bytes(212), ("192.0.2.31", 1)), (b"bad", ("192.0.2.30", 1))]

        def receive(_size):
            if len(frames) == 1:
                backend.stop.set()
            return frames.pop(0)

        backend.receiver.recvfrom.side_effect = receive
        backend._receive()
        backend.feedback.publish.assert_not_called()
        self.assertFalse(backend.ready.is_set())

    @patch.object(SimulationBackend, "_trigger", return_value=(False, "failed"))
    def test_no_simulation_stop_before_activation(self, run):
        backend = self.simulation()
        backend.shutdown()
        run.assert_not_called()
        backend.activate()
        with self.assertRaises(RuntimeError):
            backend.shutdown()

    def test_only_valid_host_state_unlocks_hardware(self):
        backend = self.hardware()
        backend.receiver = MagicMock()
        backend.feedback = MagicMock()
        packet = struct.pack("<III", 2305, 200, 1) + bytes(200)
        sources = iter(["192.0.2.31", backend.target_ip])

        def receive(_size):
            ip = next(sources)
            if ip == backend.target_ip:
                self.assertFalse(backend.ready.is_set())
                backend.stop.set()
            return packet, (ip, 1)

        backend.receiver.recvfrom.side_effect = receive
        backend._receive()
        self.assertTrue(backend.wait_ready())
        backend.feedback.publish.assert_called_once()

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    def test_feedback_loss_stops_once_and_rejects_new_velocity(self, sock):
        backend = self.hardware()
        backend.worker = MagicMock()
        backend._record_state(report(6))
        backend.last_state = 3.0
        backend.timeout = 5.0
        twist = MagicMock()
        twist.linear.x, twist.linear.y, twist.angular.z = 0.2, 0.0, 0.1
        with patch("time.monotonic", return_value=3.1):
            backend.publish(twist)
        backend._expire(4.2)
        backend._expire(4.3)
        with patch("time.monotonic", return_value=4.4), self.assertRaises(RuntimeError):
            backend.publish(twist)
        calls = sock.return_value.__enter__.return_value.sendto.call_args_list
        self.assertEqual(len(calls), 6)
        self.assertEqual(
            [struct.unpack("<IIId", c.args[0])[-1] for c in calls],
            [0.2, 0.0, -0.1, 0.0, 0.0, 0.0],
        )
