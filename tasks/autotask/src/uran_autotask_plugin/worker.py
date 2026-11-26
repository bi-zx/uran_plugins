from __future__ import annotations

import json
import logging
import math
import os
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from uran_interfaces import ContractValidator
from uran_localization_plugin import ClosedLoopManager, GeoReferenceConfig, MapProjector, PoseRegistry
from uran_navigation_plugin import StraightDriveController
from uran_navigation_plugin.depth_scan_adapter import VirtualLaserScan
from uran_navigation_plugin.terrain import terrain_cells, terrain_parameters
from uran_worker_sdk import Worker, WorkerServer

from .adapters import SimulatedNavigationBackend, ros_backend_factory
from .mission import MissionManager
from .map_mission import MapMission
from .task_models import TERMINAL_TASK_STAGES


def _segment(value: str) -> str:
    return "id_" + (re.sub(r"[^A-Za-z0-9_]", "_", str(value)) or "unknown")


@dataclass
class _MissionContext:
    operation_id: str
    task_id: str
    target: dict
    manager: MissionManager | MapMission
    move_gateway: Any
    straight_drive: Any


class _LocalMoveGateway:
    def __init__(self, worker, *, operation_id: str, task_id: str, target: dict):
        self.worker = worker
        self.operation_id = operation_id
        self.task_id = task_id
        self.target = dict(target)
        self.sequence = 0
        self.map_mission = None

    def _send(self, payload: dict, *, reason: str) -> None:
        if (not self.worker.arbiter_instance and self.worker.backend_is_simulation and
                self.worker.allow_unarbitrated_simulation):
            return
        self.sequence += 1
        now_ns = time.time_ns()
        command = {
            "schema_version": "1.0",
            "operation_id": f"{self.operation_id}-motion-{self.sequence}",
            "target": self.target,
            "controller": "auto",
            "sequence": now_ns,
            "lease_id": self.worker.lease_id(self.operation_id),
            "issued_at_ns": now_ns,
            "valid_until_ns": now_ns + self.worker.motion_validity_ns,
            "payload": payload,
            "metadata": {"source": self.worker.lease_owner(self.operation_id),
                         "task_id": self.task_id, "reason": reason},
        }
        self.worker.call_local({
            "message_type": "uran.motion.command.v1",
            "correlation_id": command["operation_id"],
            "target": {"device_id": self.target["device_id"], "instance_id": self.worker.arbiter_instance},
            "payload": command,
        })

    def velocity(self, *, linear_x: float, angular_z: float, source: str,
                 reason: str, task_id: str) -> None:
        del source, task_id
        if self.map_mission is not None and not self.map_mission.motion_allowed(linear_x, angular_z):
            if self.map_mission.waiting_for_clearance:
                # The control tick immediately publishes zero while preserving the route.
                return
            self.map_mission.motion_denied = True
            self.stop(reason="outside_traversable_route")
            return
        self._send({"kind": "base_velocity", "frame_id": self.worker.body_frame,
                    "linear_mps": {"x": float(linear_x), "y": 0.0, "z": 0.0},
                    "angular_rps": {"x": 0.0, "y": 0.0, "z": float(angular_z)}},
                   reason=reason)

    def stop(self, *, reason: str) -> None:
        self._send({"kind": "safety_action", "action": "stop", "reason": reason}, reason=reason)


class AutotaskWorker(Worker):
    plugin_id = "uran-autotask"
    plugin_version = "0.2.0"
    capabilities = ("tasks.waypoint", "tasks.outdoor", "tasks.lifecycle", "tasks.area_explore", "tasks.map_patrol")

    def configure(self, config: Mapping[str, Any]) -> None:
        self.validator = ContractValidator()
        self.config = dict(config)
        self.defaults = dict(config.get("mission_defaults") or {})
        self.expected_device_id = str(config.get("device_id") or self.identity.get("device_id") or "")
        self.arbiter_instance = str(config.get("arbiter_instance") or "")
        self.body_frame = str(config.get("body_frame","base_link"))
        self.backend_is_simulation = False
        self.allow_unarbitrated_simulation = bool(
            config.get("allow_unarbitrated_simulation", False))
        self.media_instance = str(config.get("media_instance") or "")
        self.motion_validity_ns = int(float(config.get("motion_validity_s", 0.5)) * 1_000_000_000)
        self.lease_duration_ns = int(float(config.get("lease_duration_s", 3600.0)) * 1_000_000_000)
        self.require_auto_mode = bool(config.get("require_auto_mode", True))
        self.control_mode = str(config.get("control_mode", "auto"))
        self.controller = str(config.get("controller", "auto"))
        self.battery_level = config.get("battery_level")
        self.registry = PoseRegistry(history_size=int(config.get("pose_history_size", 600)))
        self.projector = MapProjector(GeoReferenceConfig.from_dict(dict(config.get("geo_reference") or {})))
        self.closed_loop = ClosedLoopManager()
        self.contexts = {}
        self.by_target_task = {}
        self.event_sequences = {}
        self.state_fields = set()
        self.state_reporting = bool(config.get("state_reporting", True))
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.tick_interval_s = max(0.02, float(config.get("tick_interval_s", 0.1)))
        self.backend = None
        self.camera_capture = None
        self.cancelled_operations = set()
        self._ros = None
        backend_name = str(config.get("backend") or "unavailable")
        if backend_name == "simulation":
            self.backend = SimulatedNavigationBackend()
            self.backend_is_simulation = True
        elif backend_name != "unavailable":
            factory = ros_backend_factory(config)
            if factory is None:
                raise ValueError(f"no ROS adapter configured for backend: {backend_name}")
            self._configure_ros2(config, factory)

    def _configure_ros2(self, config: Mapping[str, Any], factory) -> None:
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
        except ImportError as exc:
            raise RuntimeError("ROS2 runtime is unavailable") from exc
        rclpy.init(args=None)
        node = rclpy.create_node(str(config.get("node_name") or "uran_autotask_worker"))
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            self.backend, self.camera_capture = factory(node, config)
        except Exception:
            executor.shutdown(timeout_sec=2.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            thread.join(timeout=2.0)
            raise
        self._ros = (rclpy, node, executor, thread)

    def activate(self) -> None:
        self.stop_event.clear()
        self.tick_thread = threading.Thread(target=self._tick_loop, daemon=True)
        self.tick_thread.start()

    def lease_id(self, operation_id: str) -> str:
        return f"task-lease-{operation_id}"

    def lease_owner(self, operation_id: str) -> str:
        return f"task:{operation_id}"

    @staticmethod
    def _target_key(target: Mapping[str, Any], task_id: str):
        return str(target["device_id"]), str(target["component_id"]), str(task_id)

    def _validate_target(self, request: Mapping[str, Any], command: Mapping[str, Any]) -> None:
        target = command["target"]
        routed = dict(request.get("target") or {})
        for field in ("device_id", "component_id"):
            if routed.get(field) and routed[field] != target[field]:
                raise ValueError(f"routed and document {field} differ")
        if self.expected_device_id and target["device_id"] != self.expected_device_id:
            raise ValueError("task targets another device")

    def _emit_progress(self, context: _MissionContext, *, data_type: str,
                       payload: Mapping[str, Any], urgent: bool = False) -> None:
        del data_type, urgent
        runtime = context.manager.runtime
        cancelled = (context.operation_id in self.cancelled_operations or getattr(context.manager,"outcome","") == "cancelled")
        status = "cancelled" if cancelled and runtime.stage in TERMINAL_TASK_STAGES else (
            "succeeded" if runtime.stage == "completed" else (
                "failed" if runtime.stage == "aborted" else "running"))
        sequence = self.event_sequences.get(context.operation_id, 0) + 1
        self.event_sequences[context.operation_id] = sequence
        if payload.get("slam"):
            session = {**payload["slam"], "schema_version": "1.0", "map_id": payload["map_id"],
                       "reference_mode": payload["reference_mode"]}
            self.dispatch_local({"message_type": "uran.mapping.session-command.v1",
                                 "correlation_id": context.operation_id, "payload": session})
        self.emit_operation(context.operation_id, sequence, status, dict(payload))

    def _write_context_state(self, context: _MissionContext, name: str, value: Any) -> None:
        if not self.state_reporting:
            return
        field = f"task.{_segment(context.operation_id)}.{_segment(name)}"
        if field not in self.state_fields:
            self.register_state(field, "any", persistent=False)
            self.state_fields.add(field)
        self.set_state(field, value, persistent=False)

    def _lease(self, context: _MissionContext, *, acquire: bool, reason: str) -> None:
        if not self.arbiter_instance:
            if self.backend_is_simulation and self.allow_unarbitrated_simulation:
                return
            raise RuntimeError("arbiter_instance is required for mission motion")
        now_ns = time.time_ns()
        document = {
            "schema_version": "1.0", "lease_id": self.lease_id(context.operation_id),
            "resource": {"device_id": context.target["device_id"],
                         "component_id": context.target["component_id"],
                         "resource_group": str(self.config.get("resource_group") or "base-motion")},
            "owner": self.lease_owner(context.operation_id), "task_id": context.task_id,
            "reason": reason, "priority": int(self.config.get("lease_priority", 50)),
            "acquired_at_ns": now_ns, "expires_at_ns": now_ns + self.lease_duration_ns,
        }
        self.call_local({
            "message_type": "uran.control-lease.acquire.v1" if acquire else "uran.control-lease.release.v1",
            "correlation_id": f"{context.operation_id}-lease-{now_ns}",
            "target": {"device_id": context.target["device_id"], "instance_id": self.arbiter_instance},
            "payload": document,
        })

    def _publish_media(self, context: _MissionContext, *, action: str, channel_id: str) -> None:
        if not self.media_instance:
            raise RuntimeError("media_instance is required for mission media actions")
        now_ns = time.time_ns()
        operation_id = f"{context.operation_id}-media-{now_ns}"
        document = {
            "schema_version": "1.0", "operation_id": operation_id,
            "target": {"device_id": context.target["device_id"], "component_id": "camera"},
            "session_id": channel_id, "channel_id": channel_id, "action": action,
            "protocol": str(self.config.get("media_protocol") or "webrtc"), "timestamp_ns": now_ns,
        }
        self.call_local({"message_type": "uran.media.session-command.v1",
                             "correlation_id": operation_id,
                             "target": {**document["target"], "instance_id": self.media_instance,
                                        "capability_id": "media.session"},
                             "payload": document})

    def _new_context(self, command: Mapping[str, Any]) -> _MissionContext:
        operation_id = str(command["operation_id"])
        target = dict(command["target"])
        gateway = _LocalMoveGateway(self, operation_id=operation_id,
                                    task_id=str(command["task_id"]), target=target)
        logger = logging.getLogger(f"uran_autotask.{operation_id}")
        straight_config = dict(self.config.get("straight_drive") or {})
        is_map_task = command["task_type"] in ("area_explore", "map_patrol")
        if is_map_task:
            straight_config["control_hz"] = min(float(straight_config.get("control_hz",20.0)), 1/self.tick_interval_s)
            resolution = float((command.get("parameters") or {}).get("resolution_m", self.config.get("mapping", {}).get("resolution_m", 0.5)))
            tolerance = min(0.15, resolution * 0.3)
            straight_config.update(target_tolerance_m=tolerance, target_tolerance_relaxed_m=tolerance,
                                   target_tolerance_final_m=tolerance, goal_pass_margin_m=tolerance)
        straight = StraightDriveController(
            config=straight_config, move_gateway=gateway,
            turn_clearance=(lambda radius: context.manager.turn_clearance(radius)) if is_map_task else None,
            pose_getter=self.registry.latest_visual_pose,
            map_pose_getter=(lambda: context.manager.pose) if is_map_task else self.registry.latest_map_pose,
            now_ns_getter=time.time_ns, logger=logger,
            control_state_getter=lambda: {"control_mode": self.control_mode,
                                          "controller": self.controller,
                                          "battery_level": self.battery_level})
        context = _MissionContext(operation_id, str(command["task_id"]), target, None, gateway, straight)
        if is_map_task:
            mapping_config = dict(self.config.get("mapping") or {})
            mapping_config.setdefault("progress_report_interval_s", self.config.get("progress_report_interval_s", 1.0))
            data_dir = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local" / "share"))
            database = mapping_config.get("map_database", data_dir / "uran" / "maps.sqlite3")
            manager = MapMission(command, mapping_config, database, straight,
                lambda acquire, reason: self._lease(context, acquire=acquire, reason=reason),
                lambda: self._emit_progress(context, data_type="task_progress", payload=context.manager.build_status_payload()),
                lambda: self.control_mode)
            context.manager = manager
            gateway.map_mission = manager
            return context
        context.manager = MissionManager(
            logger=logger, backend=self.backend, camera_capture=self.camera_capture,
            projector=self.projector, closed_loop_manager=self.closed_loop,
            pose_registry=self.registry, control_mode_getter=lambda: self.control_mode,
            controller_getter=lambda: self.controller, battery_level_getter=lambda: self.battery_level,
            now_ns_getter=time.time_ns, stamp_getter=time.time_ns,
            publish_uplink=lambda **kwargs: self._emit_progress(context, **kwargs),
            write_state=lambda name, value: self._write_context_state(context, name, value),
            write_motion_control_lock=lambda active, task_id, reason: self._lease(
                context, acquire=active, reason=reason),
            publish_media_control=lambda **kwargs: self._publish_media(context, **kwargs),
            set_map_pose_reporting_enabled=lambda enabled: None, move_gateway=gateway,
            straight_drive_controller=straight, mission_defaults=self.defaults,
            outdoor_goal_resolver_cfg=dict(self.config.get("outdoor_goal_resolver") or {}),
            outdoor_pose_aligner_cfg=dict(self.config.get("outdoor_pose_aligner") or {}),
            gps_vo_yaw_aligner_cfg=dict(self.config.get("gps_vo_yaw_aligner") or {}),
            outdoor_start_alignment_cfg=dict(self.config.get("outdoor_start_alignment") or {}),
            progress_report_interval_s=float(self.config.get("progress_report_interval_s", 1.0)),
            require_auto_mode=self.require_auto_mode,
            media_actions_cfg=dict(self.config.get("media_actions") or {}))
        return context

    def invoke(self, request: Mapping[str, Any]) -> Mapping[str, Any]:
        if request.get("message_type") == "uran.sensors.observation.v1":
            return self._observation(request)
        if request.get("message_type") != "uran.tasks.command.v1":
            raise ValueError("unsupported message_type")
        command = dict(request.get("payload") or {})
        self.validator.validate("tasks/command.schema.json", command)
        self._validate_target(request, command)
        key = self._target_key(command["target"], command["task_id"])
        action = str(command["action"])
        with self.lock:
            if action == "start":
                if key in self.by_target_task:
                    existing = self.contexts[self.by_target_task[key]]
                    if existing.manager.runtime.stage not in TERMINAL_TASK_STAGES:
                        raise ValueError("matching task is already active")
                map_task = command["task_type"] in ("area_explore", "map_patrol")
                for active in self.contexts.values():
                    if not active.manager.has_active_task():
                        continue
                    other_map = isinstance(active.manager, MapMission)
                    if (map_task or other_map) and (active.target["device_id"],active.target["component_id"]) == key[:2]:
                        raise ValueError("motion component is already in use")
                    if (other_map and not active.manager.patrol and command["task_type"] == "area_explore" and
                            active.manager.grid.map_id == (command.get("parameters") or {}).get("map_id")):
                        raise ValueError("survey map is already in use")
                if self.backend is None and not map_task:
                    raise RuntimeError("task navigation backend is unavailable")
                if not self.arbiter_instance and not self.allow_unarbitrated_simulation:
                    raise RuntimeError("arbiter_instance is required for mission motion")
                context = self._new_context(command)
                context.manager.handle_task_command(
                    action="start", task_id=context.task_id, task_type=str(command["task_type"]),
                    task_params_json=json.dumps(command.get("parameters") or {}))
                self.contexts[context.operation_id] = context
                self.by_target_task[key] = context.operation_id
            else:
                original = self.by_target_task.get(key)
                if not original:
                    raise ValueError("matching task does not exist")
                context = self.contexts[original]
                if action == "pause":
                    result = context.manager.pause_current_operation(reason="paused_by_command")
                elif action == "resume":
                    result = context.manager.resume_current_operation()
                elif action == "stop":
                    result = context.manager.stop_current_operation(reason="stopped_by_command")
                else:
                    raise ValueError("update_params is not implemented")
                if not result["accepted"]:
                    raise ValueError(result["message"])
            status_payload = context.manager.build_status_payload()
            status = "failed" if context.manager.runtime.stage == "aborted" else (
                "accepted" if action == "start" else "succeeded")
            return {"status": status, "operation_id": request["operation_id"], "payload": status_payload}

    def _observation(self, request: Mapping[str, Any]) -> Mapping[str, Any]:
        document = dict(request.get("payload") or {})
        self.validator.validate("sensors/observation.schema.json", document)
        value = document.get("value")
        if not isinstance(value, Mapping):
            raise ValueError("observation value must be an object")
        value = dict(value)
        kind = str(document["observation_type"])
        timestamp_ns = int(document["timestamp_ns"])
        device_id = document["source"]["device_id"]
        if self.expected_device_id and device_id != self.expected_device_id:
            raise ValueError("observation belongs to another device")
        projections = []
        with self.lock:
            missions = [c.manager for c in self.contexts.values() if isinstance(c.manager, MapMission)
                      and c.target["device_id"] == device_id and c.manager.has_active_task() and c.manager.slam_ready]
            position_recorded = self.registry.record_observation(kind, value, timestamp_ns, document.get("frame_id"))
            if kind == "slam_session_state":
                context = self.contexts.get(value["operation_id"])
                if (context and isinstance(context.manager,MapMission) and context.manager.has_active_task()
                        and context.target["device_id"] == device_id and context.manager.grid.map_id == value["map_id"]
                        and context.manager.manage_slam):
                    context.manager.update_slam(value)
            elif kind in {"gps", "gps_fix", "geographic_position"}:
                for manager in missions:
                    manager.update_gps({**self.registry.gps_position(),"horizontal_fix_valid":value.get("horizontal_fix_valid") is True}, timestamp_ns)
            elif kind in {"terrain_cells", "depth_rays", "slam_pose"} or (kind == "map_pose" and "map_id" in value):
                map_id = value["map_id"]
                frame = document["frame_id"]
                for manager in missions:
                    if manager.grid.map_id != map_id or manager.grid.frame_id != frame:
                        continue
                    if kind in {"map_pose", "slam_pose"}:
                        normalized = self.registry.latest_map_pose()
                        manager.update_pose({**value, "yaw_deg": normalized["yaw_deg"]}, timestamp_ns)
                    elif (manager.runtime.stage != "paused" and timestamp_ns >= manager.revision_start and
                          value.get("localization_revision",manager.localization_revision) == manager.localization_revision):
                        if kind == "depth_rays":
                            pose = manager.poses.nearest_map_pose(timestamp_ns=timestamp_ns, max_delta_s=manager.max_pair_delta)
                            if pose is None:
                                continue
                            groups = [g for g in value["beams"] if manager.revision_start <= g.get("timestamp_ns",timestamp_ns) <= timestamp_ns]
                            if groups:
                                projections.append((manager, manager.localization_revision, (pose["x"],pose["y"]),groups))
                        elif (terrain_parameters(value.get("terrain") or {}) == manager.grid.terrain and
                              value.get("resolution_m", manager.grid.resolution) == manager.grid.resolution):
                            manager.update_terrain(value["cells"], timestamp_ns)
            elif kind == "laser_scan":
                scan = VirtualLaserScan.from_observation(value)
                for context in self.contexts.values():
                    if (context.target["device_id"] != device_id or not context.manager.has_active_task() or
                            isinstance(context.manager,MapMission) and not context.manager.slam_ready):
                        continue
                    map_task = isinstance(context.manager, MapMission)
                    if (map_task or context.straight_drive.turn_radius_m is not None) and document.get("frame_id") != self.body_frame:
                        continue
                    if map_task:
                        if timestamp_ns <= context.manager.last_scan_stamp:
                            continue
                        context.manager.last_scan_stamp = timestamp_ns
                        context.manager.scan_usable = any(r > 0 and r >= scan.range_min for r in scan.ranges)
                    context.straight_drive.update_scan(scan)
            elif not position_recorded:
                raise ValueError(f"unsupported task observation_type: {kind}")
        for manager, revision, body, groups in projections:
            history = manager.surfaces
            frames = ([history.project(g,g.get("ground_xyz",value["ground_xyz"]),body,g.get("timestamp_ns",timestamp_ns))
                       for g in groups] if history is not None else [])
            cells = terrain_cells(groups, value["ground_xyz"], manager.grid.resolution, manager.terrain_config, body)
            with self.lock:
                if (manager.has_active_task() and manager.slam_ready and manager.runtime.stage != "paused"
                        and manager.localization_revision == revision):
                    manager.update_terrain(cells, timestamp_ns, frames, groups)
        return {"status": "succeeded", "operation_id": request["operation_id"],
                "payload": {"observation_type": kind, "updated": True}}

    def cancel(self, operation_id: str) -> Mapping[str, Any]:
        with self.lock:
            context = self.contexts.get(operation_id)
            if context is None:
                raise ValueError("operation does not exist")
            if not isinstance(context.manager,MapMission):
                self.cancelled_operations.add(operation_id)
            result = context.manager.stop_current_operation(reason="cancelled_by_operation")
            if not result["accepted"]:
                raise ValueError(result["message"])
        status = "running" if context.manager.has_active_task() else "cancelled"
        return {"status": status, "operation_id": operation_id, "payload": context.manager.build_status_payload()}

    def on_state(self, subscription_id: str, field: str,
                 value: Mapping[str, Any], sequence: int) -> None:
        del subscription_id, sequence
        item = value.get("value")
        if field == f"device.{self.expected_device_id}.control.mode":
            self.control_mode = str(item)
        elif field == f"device.{self.expected_device_id}.control.controller":
            self.controller = str(item)
        elif field.endswith(".battery.id_level"):
            self.battery_level = float(item)

    def _tick_loop(self) -> None:
        next_tick = time.monotonic() + self.tick_interval_s
        while not self.stop_event.wait(max(0.0, next_tick - time.monotonic())):
            next_tick = time.monotonic() + self.tick_interval_s
            with self.lock:
                for context in list(self.contexts.values()):
                    if context.manager.runtime.stage in TERMINAL_TASK_STAGES:
                        continue
                    try:
                        context.manager.tick()
                        context.manager.tick_control()
                    except Exception as exc:
                        logging.getLogger(__name__).error("mission tick failed: %s", exc)

    def deactivate(self) -> None:
        self.stop_event.set()
        if hasattr(self, "tick_thread"):
            self.tick_thread.join(timeout=2.0)
        with self.lock:
            for context in self.contexts.values():
                if context.manager.has_active_task():
                    context.manager.stop_current_operation(reason="worker_deactivated")

    def shutdown(self) -> None:
        if self._ros is None:
            return
        rclpy, node, executor, thread = self._ros
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        thread.join(timeout=2.0)
        self._ros = None


def worker_factory() -> Worker:
    return AutotaskWorker()


def main() -> int:
    return WorkerServer(worker_factory()).serve()
