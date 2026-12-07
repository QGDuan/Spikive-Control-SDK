#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
spikive_manager / node_manager.py
--------------------------------

Per-drone supervisor for the Spikive ROS1 stack.

Responsibilities
================
- Start and stop logical "launches" such as MavRos, Lidar_Driver, LIO, and Planner.
- Publish a 1 Hz AutoManager status that the Lichtblick frontend uses to
  drive the Robot card's Start / Stop button.
- Refuse start/shutdown while the drone is armed (/mavros/state.armed).
- Keep its own log stream isolated from rosout so SLAM/Planner spam does
  not drown out manager events.
- Manage child processes via Popen + setsid, allowing reliable group kill.

Topics
======
- /drone_{id}_manage_launch         (srv)  spikive_control_sdk/ManageLaunch
- /drone_{id}_auto_manager_status   (pub)  spikive_control_sdk/AutoManager
- /mavros/state                     (sub)  mavros_msgs/State

Logs (per-drone)
================
~/spikive_logs/drone_{id}/
  manager.log               -- this node's events (one file, no rosout)
  drivers/{LaunchName}.log  -- stdout+stderr of each driver child
  algo/{LaunchName}.log     -- stdout+stderr of each algorithm child
"""

from __future__ import annotations

import logging
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from typing import Callable, Dict, List, Optional, Set, Tuple

import rospkg
import rospy
import yaml
from std_msgs.msg import Bool

from spikive_control_sdk.msg import AutoManager
from spikive_control_sdk.srv import ManageLaunch, ManageLaunchRequest, ManageLaunchResponse

try:
    from mavros_msgs.msg import State as MavrosState
    _MAVROS_AVAILABLE = True
except ImportError:  # mavros_msgs may not be installed at build time
    MavrosState = None
    _MAVROS_AVAILABLE = False


# ----- constants -------------------------------------------------------------

STATUS_PUBLISH_HZ = 1.0
ROSNODE_LIST_INTERVAL = 1.0          # seconds between rosnode list polls during readiness wait
REGISTRY_QUERY_TIMEOUT = 3.0
STARTUP_CHECK_INTERVAL = 0.1        # poll for child exit or shutdown during blocking operations
HEALTH_POLL_INTERVAL = 2.0           # background health update period
GRACE_SHUTDOWN_SEC = 5.0             # SIGINT -> SIGKILL grace period for child groups
INTER_LAUNCH_DELAY_SEC = 0.5         # small breathing room between sequential launches
MAVROS_STATE_TOPIC = "/mavros/state"  # mandatory aircraft-internal safety interlock source
MAVROS_STATE_MAX_AGE_SEC = 3.0       # command-time armed check freshness window

# Status integers for AutoManager subsystem fields.
ST_NOT_RUNNING = 0
ST_PARTIAL = 1
ST_READY = 2

# Mode strings broadcast in AutoManager.mode.
MODE_IDLE = "idle"
MODE_STARTING = "starting"
MODE_READY = "ready"
MODE_STOPPING = "stopping"
MODE_ERROR = "error"


# ----- color terminal formatter (manager's own console only) -----------------


class _ColorFormatter(logging.Formatter):
    _COLORS = {
        "DEBUG": "\033[36m",
        "INFO": "\033[32m",
        "WARNING": "\033[33m",
        "ERROR": "\033[31m",
        "CRITICAL": "\033[1;41m",
    }
    _RESET = "\033[0m"

    def format(self, record: logging.LogRecord) -> str:
        color = self._COLORS.get(record.levelname, "")
        msg = super().format(record)
        return f"{color}{msg}{self._RESET}"


def _setup_logger(drone_id: str, log_root: str) -> logging.Logger:
    """Manager logger that does NOT propagate to rosout, so SLAM/Planner spam
    via /rosout cannot drown out manager events. Writes a dedicated file plus
    color-coded stderr."""
    log_dir = os.path.join(os.path.expanduser(log_root), f"drone_{drone_id}")
    os.makedirs(log_dir, exist_ok=True)

    logger = logging.getLogger(f"spikive_manager.drone_{drone_id}")
    logger.setLevel(logging.DEBUG)
    logger.propagate = False  # critical: stay out of rosout

    # File handler -- everything.
    fh = logging.FileHandler(os.path.join(log_dir, "manager.log"))
    fh.setLevel(logging.DEBUG)
    fh.setFormatter(
        logging.Formatter("%(asctime)s [%(levelname)s] %(message)s")
    )
    logger.addHandler(fh)

    # Console handler -- INFO+, colored.
    ch = logging.StreamHandler(sys.stderr)
    ch.setLevel(logging.INFO)
    ch.setFormatter(_ColorFormatter("%(asctime)s [%(levelname)s] %(message)s"))
    logger.addHandler(ch)

    return logger


# ----- ManagedProcess --------------------------------------------------------


class ManagedProcess:
    """Wraps a single subprocess.Popen that runs a roslaunch (or any shell)
    command. Each instance owns its log fd so output never mixes with
    other launches or with the manager's own log."""

    def __init__(self, name: str, cmd: str, log_path: str, logger: logging.Logger):
        self.name = name
        self.cmd = cmd
        self.log_path = log_path
        self.log = logger
        self._popen: Optional[subprocess.Popen] = None
        self._log_fd = None
        self.started_at: Optional[float] = None

    def exit_code(self) -> Optional[int]:
        return self._popen.poll() if self._popen is not None else None

    def is_alive(self) -> bool:
        child = self._popen
        return child is not None and child.poll() is None

    def has_group(self) -> bool:
        child = self._popen
        if child is None:
            return False
        child.poll()  # Reap the leader before checking its process group.
        try:
            os.killpg(child.pid, 0)
            return True
        except ProcessLookupError:
            return False

    def start(self) -> None:
        if self.is_alive():
            self.log.warning("ManagedProcess[%s] already running, skip start", self.name)
            return
        self._cleanup_fd()
        os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
        self._log_fd = open(self.log_path, "ab", buffering=0)
        self._log_fd.write(
            f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} starting: {self.cmd} =====\n".encode()
        )
        self._popen = subprocess.Popen(
            self.cmd,
            shell=True,
            executable="/bin/bash",
            stdout=self._log_fd,
            stderr=subprocess.STDOUT,
            start_new_session=True,  # own process group -> killpg works cleanly
            close_fds=True,
        )
        self.started_at = time.time()
        self.log.info("Started [%s] pid=%d (log=%s)", self.name, self._popen.pid, self.log_path)

    def stop(self, grace_sec: float = GRACE_SHUTDOWN_SEC) -> None:
        if self._popen is None:
            return
        pgid = self._popen.pid  # start_new_session makes the child's PID its PGID.
        if self._log_fd is not None:
            self._log_fd.write(f"===== {time.strftime('%Y-%m-%d %H:%M:%S')} stopping =====\n".encode())
        for sig, timeout in ((signal.SIGINT, grace_sec), (signal.SIGKILL, 2.0)):
            if not self.has_group():
                break
            self.log.info("Stopping [%s] pgid=%d signal=%s", self.name, pgid, sig)
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while self.has_group() and time.monotonic() < deadline:
                time.sleep(0.1)
        if self.has_group():
            raise RuntimeError(f"Process group for '{self.name}' is still present")
        self._cleanup_fd()
        self._popen = None
        self.started_at = None

    def _cleanup_fd(self) -> None:
        if self._log_fd is not None:
            try:
                self._log_fd.write(
                    f"===== {time.strftime('%Y-%m-%d %H:%M:%S')} stopped =====\n\n".encode()
                )
                self._log_fd.close()
            except Exception:
                pass
            self._log_fd = None


# ----- NodeManager -----------------------------------------------------------


class StartupStopped(Exception):
    """An active startup must be cleaned up."""


class NodeManager:
    def __init__(self) -> None:
        rospy.init_node("node_manager", anonymous=False)

        self.drone_id: str = str(rospy.get_param("~drone_id", "")).strip()
        if not self.drone_id:
            rospy.logfatal("spikive_manager: ~drone_id is required")
            raise SystemExit(2)

        log_root = rospy.get_param("~log_root", "~/spikive_logs")
        self.log_root = os.path.expanduser(str(log_root))
        self.log = _setup_logger(self.drone_id, self.log_root)

        # Topic names follow the existing /drone_{id}_<base> convention.
        self.status_topic = f"/drone_{self.drone_id}_auto_manager_status"
        # MAVROS state is internal to this aircraft computer and is not
        # drone-id namespaced. The frontend consumes only AutoManager.armed.
        self.mavros_state_topic = MAVROS_STATE_TOPIC

        self.log.info(
            "spikive_manager booting drone_id=%s status=%s mavros_state=%s",
            self.drone_id, self.status_topic, self.mavros_state_topic,
        )

        # ---- config ---------------------------------------------------------
        config_path = rospy.get_param(
            "~config_path",
            os.path.join(rospkg.RosPack().get_path("spikive_control_sdk"), "config", "manager", "launch_config.yaml"),
        )
        self.launches: Dict[str, dict] = self._load_config(config_path)
        # Topological order of launch names (raises if a cycle is detected).
        boot_drivers = rospy.get_param("~boot_drivers", [])
        if not isinstance(boot_drivers, list) or any(
                name not in self.launches or not self.launches[name]["nodes"] for name in boot_drivers):
            raise ValueError("boot_drivers must list configured launches with observable ROS nodes")
        self.boot_drivers = set(boot_drivers)
        self.launch_order = [name for name in self._topo_sort(self.launches)
                             if name not in self.boot_drivers]
        self.log.info("Drivers managed at desktop startup: %s", sorted(self.boot_drivers))
        self.log.info("Launch order: %s", " -> ".join(self.launch_order))

        # ---- process registry ----------------------------------------------
        self.processes: Dict[str, ManagedProcess] = {}
        for name, cfg in self.launches.items():
            log_path = os.path.join(
                self.log_root, f"drone_{self.drone_id}",
                cfg.get("group", "misc"), f"{name}.log",
            )
            cmd = cfg["launch_cmd"].replace("${DRONE_ID}", self.drone_id)
            cfg["nodes"] = [n.replace("${DRONE_ID}", self.drone_id) for n in cfg.get("nodes", [])]
            if name in self.boot_drivers:
                continue
            self.processes[name] = ManagedProcess(
                name=name, cmd=cmd, log_path=log_path, logger=self.log,
            )

        # ---- runtime state --------------------------------------------------
        self._lock = threading.RLock()
        self.mode: str = MODE_IDLE
        self.is_active: bool = False
        self.starting: bool = False
        self.stopping: bool = False
        self.armed: bool = False
        self.mavros_connected: bool = False
        self.mavros_guided: bool = False
        self.mavros_manual_input: bool = False
        self.mavros_mode: str = ""
        self.mavros_system_status: int = 0
        self.mavros_state_stamp: str = ""
        self.mavros_state_rx_time: Optional[float] = None
        self._mavros_state_seen: bool = False
        self._last_mavros_log_snapshot = None
        self.last_error: str = ""
        self.last_error_seq: int = 0

        # Cache of the most recent rosnode list output (refreshed by health thread).
        self._running_nodes: Set[str] = set()
        self._running_nodes_lock = threading.Lock()

        self._admission_lock = threading.Lock()
        self._active_operation = None
        self._operation_lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._refresh_lock = threading.Lock()
        registry_known = self._refresh_running_nodes()
        self._recover_state()

        # ---- ROS I/O --------------------------------------------------------
        self._status_pub = rospy.Publisher(self.status_topic, AutoManager, queue_size=10)
        self._slam_expected_pub = rospy.Publisher(
            f"/drone_{self.drone_id}_slam_expected", Bool, queue_size=1, latch=True)
        if registry_known and "LIO" in self.processes:
            self._slam_expected_pub.publish(Bool(data=self._check_subsystem("LIO") != ST_NOT_RUNNING))

        if _MAVROS_AVAILABLE:
            self._mavros_state_sub = rospy.Subscriber(
                self.mavros_state_topic, MavrosState, self._on_mavros_state, queue_size=4,
            )
        else:
            self.log.critical(
                "mavros_msgs not importable; mandatory %s armed interlock unavailable",
                self.mavros_state_topic,
            )
            raise SystemExit(4)

        # ---- threads --------------------------------------------------------
        self._health = threading.Thread(target=self._health_loop, name="health_loop", daemon=True)
        self._health.start()
        self._status_timer = rospy.Timer(
            rospy.Duration(1.0 / STATUS_PUBLISH_HZ), self._publish_status,
        )
        rospy.on_shutdown(self._shutdown_hook)

        self._service = rospy.Service(f"/drone_{self.drone_id}_manage_launch", ManageLaunch, self._manage_launch)

        self.log.info(
            "spikive_manager ready (mode=%s is_active=%s)", self.mode, self.is_active,
        )

    # ------------------------------------------------------------------ config

    def _load_config(self, path: str) -> Dict[str, dict]:
        if not os.path.exists(path):
            self.log.error("Config file not found: %s", path)
            raise SystemExit(3)
        with open(path, "r") as f:
            data = yaml.safe_load(f) or {}
        launches = data.get("launches", {}) or {}
        if not launches:
            self.log.error("Config has no 'launches' section: %s", path)
            raise SystemExit(3)
        if "All" in launches:
            raise ValueError("Launch name All is reserved for the backend group")
        for name, cfg in launches.items():
            if "launch_cmd" not in cfg:
                self.log.error("Launch '%s' missing 'launch_cmd'", name)
                raise SystemExit(3)
            cfg.setdefault("nodes", [])
            cfg.setdefault("group", "misc")
            cfg.setdefault("depends_on", [])
            cfg.setdefault("start_timeout", 8.0)
            cfg.setdefault("ready_delay", 0.0)
        self.log.info("Loaded %d launches from %s", len(launches), path)
        return launches

    @staticmethod
    def _topo_sort(launches: Dict[str, dict]) -> List[str]:
        """Kahn's algorithm. Stable order for deterministic startup."""
        in_deg: Dict[str, int] = {n: 0 for n in launches}
        edges: Dict[str, List[str]] = {n: [] for n in launches}
        for name, cfg in launches.items():
            for dep in cfg.get("depends_on", []):
                if dep not in launches:
                    raise ValueError(f"Launch '{name}' depends on unknown '{dep}'")
                edges[dep].append(name)
                in_deg[name] += 1
        ordered: List[str] = []
        ready = deque(sorted(n for n, d in in_deg.items() if d == 0))
        while ready:
            n = ready.popleft()
            ordered.append(n)
            for m in sorted(edges[n]):
                in_deg[m] -= 1
                if in_deg[m] == 0:
                    ready.append(m)
        if len(ordered) != len(launches):
            raise ValueError("Dependency cycle detected in launch_config.yaml")
        return ordered

    # ------------------------------------------------------------------ ROS callbacks

    def _on_mavros_state(self, msg) -> None:  # MavrosState (or None at type-check time)
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        stamp_text = "unset"
        if stamp is not None:
            stamp_text = f"{getattr(stamp, 'secs', 0)}.{getattr(stamp, 'nsecs', 0):09d}"

        snapshot = (
            bool(getattr(msg, "connected", False)),
            bool(getattr(msg, "armed", False)),
            bool(getattr(msg, "guided", False)),
            bool(getattr(msg, "manual_input", False)),
            str(getattr(msg, "mode", "")),
            int(getattr(msg, "system_status", 0)),
            stamp_text,
        )
        log_snapshot = snapshot[:-1]

        should_log = False
        armed_changed = False
        first_state = False
        with self._lock:
            first_state = not self._mavros_state_seen
            armed_changed = snapshot[1] != self.armed
            self.mavros_connected = snapshot[0]
            self.armed = snapshot[1]
            self.mavros_guided = snapshot[2]
            self.mavros_manual_input = snapshot[3]
            self.mavros_mode = snapshot[4]
            self.mavros_system_status = snapshot[5]
            self.mavros_state_stamp = snapshot[6]
            self.mavros_state_rx_time = time.time()
            if not self._mavros_state_seen or log_snapshot != self._last_mavros_log_snapshot:
                should_log = True
            self._mavros_state_seen = True
            self._last_mavros_log_snapshot = log_snapshot

        if armed_changed:
            self.log.warning("MAVROS armed state changed: %s", self._format_mavros_state())
            self._publish_status_immediate()
        elif should_log:
            self.log.info("MAVROS state: %s", self._format_mavros_state())
            if first_state:
                self._publish_status_immediate()

    def _interlock(self, operation: str, already_stopped: bool = False) -> Optional[str]:
        if self._stop_evt.is_set():
            return "Manager is shutting down"
        with self._lock:
            fresh = self._is_mavros_state_fresh()
            if fresh and self.armed:
                return f"REJECTED: drone armed, aborting {operation}"
            if not fresh and operation == "stop" and not already_stopped:
                return f"REJECTED: MAVROS state missing or stale, aborting {operation}"
        return None

    def _manage_launch(self, req):
        name = req.launch_name
        if name != "All" and name not in self.launches:
            return ManageLaunchResponse(False, f"Unknown launch: {name}", [], "rejected")
        if req.operation not in (ManageLaunchRequest.START, ManageLaunchRequest.STOP):
            return ManageLaunchResponse(False, f"Unknown operation: {req.operation}", [], "rejected")
        if name in self.boot_drivers:
            return ManageLaunchResponse(False, f"'{name}' is managed by start_up.sh", [], "rejected")
        starting = req.operation == ManageLaunchRequest.START
        target = "Backend" if name == "All" else name
        final = "ready" if starting else "stopped"
        completed = ManageLaunchResponse(True, f"{target} {final}", [], final)
        with self._admission_lock:
            if self._stop_evt.is_set():
                return ManageLaunchResponse(False, "Manager is shutting down", [], "rejected")
            if self._active_operation is not None:
                if self._active_operation == (name, req.operation):
                    phase = "starting" if starting else "stopping"
                    return ManageLaunchResponse(True, f"{target} is {phase}", [], phase)
                active_name, operation = self._active_operation
                phase = "starting" if operation == ManageLaunchRequest.START else "stopping"
                return ManageLaunchResponse(False, f"Manager busy: {active_name} is {phase}", [], "conflict")
            with self._refresh_lock:
                response = self._precheck(name, starting, completed)
            if response is not None:
                return response
            if not self._operation_lock.acquire(blocking=False):
                return ManageLaunchResponse(False, "Manager is shutting down", [], "rejected")
            self._active_operation = (name, req.operation)
        try:
            if name == "All":
                error = self._start_backend() if starting else self._stop_backend()
            else:
                self._set_transition(starting)
                error = self._finish_transition(self._operate_launch(name, starting))
            return ManageLaunchResponse(False, error, [], "failed") if error else completed
        except Exception as exc:
            error = f"Cannot manage '{name}': {exc}"
            self._finish_transition(error)
            return ManageLaunchResponse(False, error, [], "failed")
        finally:
            with self._admission_lock:
                self._active_operation = None
                self._operation_lock.release()

    def _precheck(self, name, starting, completed):
        # Admission reads one registry snapshot across all members and dependencies.
        snapshot, _ = self._read_registry()
        if snapshot is None:
            return ManageLaunchResponse(False, "Cannot query ROS node registry", [], "unknown")
        names = self.launch_order if name == "All" else [name]
        stopped = all(self._check_subsystem(n) == ST_NOT_RUNNING and
                      not self.processes[n].has_group() for n in names)
        reason = self._interlock("start" if starting else "stop", already_stopped=stopped)
        if reason:
            return ManageLaunchResponse(False, reason, [], "rejected")
        if not starting and stopped:
            if "LIO" in names and "LIO" in self.processes:
                self._slam_expected_pub.publish(Bool(data=False))
            return completed
        if starting and name != "All":
            missing = [dep for dep in self.launches[name]["depends_on"]
                       if self._check_subsystem(dep) != ST_READY]
            if missing:
                return ManageLaunchResponse(False, "Dependencies not ready", missing, "rejected")
        if starting:
            for n in names:
                if self._check_subsystem(n) != ST_NOT_RUNNING and not self.processes[n].has_group():
                    return ManageLaunchResponse(False, f"'{n}' has external nodes; Manager does not own them",
                                                [], "rejected")
        if starting and all(self.processes[n].is_alive() and self._check_subsystem(n) == ST_READY
                            for n in names):
            return completed
        return None

    def _set_transition(self, starting):
        with self._lock:
            self.starting = starting
            self.stopping = not starting
            self.mode = MODE_STARTING if starting else MODE_STOPPING
        self._publish_status_immediate()

    def _finish_transition(self, error=None, expected_mode=None):
        known = self._refresh_running_nodes()
        with self._lock:
            self.starting = self.stopping = False
            self._update_observed_state()
            if not known and not error:
                error = "Cannot query ROS node registry"
            if not error and expected_mode and self.mode != expected_mode:
                error = f"Expected backend {expected_mode}, observed {self.mode}"
            if error:
                self._set_error(error, "lifecycle")
                return error
            else:
                self.last_error = ""
        self._publish_status_immediate()
        return None

    def _operate_launch(self, name, starting):
        process = self.processes[name]
        status = self._check_subsystem(name)
        owned = process.has_group()
        if not owned and status != ST_NOT_RUNNING:
            return f"'{name}' has external nodes; Manager does not own them"
        if starting:
            if owned:
                if process.is_alive() and status == ST_READY:
                    return None
                return f"'{name}' is partially running; stop it before restarting"
            if name == "LIO":
                self._slam_expected_pub.publish(Bool(data=True))
            return self._start_launch(name)
        else:
            process.stop()
            # A separately owned roslaunch child may take time to unregister.
            deadline = time.monotonic() + GRACE_SHUTDOWN_SEC
            while True:
                if not self._refresh_running_nodes():
                    return "Cannot query ROS node registry"
                if self._check_subsystem(name) == ST_NOT_RUNNING and not process.has_group():
                    if name == "LIO":
                        self._slam_expected_pub.publish(Bool(data=False))
                    return None
                if time.monotonic() >= deadline:
                    return f"'{name}' still has registered nodes or a process group after stopping"
                time.sleep(0.2)
        return None

    # ------------------------------------------------------------------ lifecycle

    def _start_backend(self) -> Optional[str]:
        """Start every launch in topological order with readiness checks."""
        self._set_transition(True)
        error = None
        try:
            for name in self.launch_order:
                if not self._refresh_running_nodes():
                    error = "Cannot query ROS node registry"
                    break
                missing = [dep for dep in self.launches[name]["depends_on"]
                           if self._check_subsystem(dep) != ST_READY]
                if missing:
                    error = f"Dependencies not ready for {name}: {missing}"
                    break
                error = self._interlock("start_backend") or self._operate_launch(name, True)
                if error:
                    break
                self._stop_evt.wait(INTER_LAUNCH_DELAY_SEC)
        except Exception as exc:
            error = str(exc)
        return self._finish_transition(error, MODE_READY)

    def _stop_backend(self) -> Optional[str]:
        self._set_transition(False)
        errors = []
        try:
            for name in reversed(self.launch_order):
                if not self._refresh_running_nodes():
                    errors.append("Cannot query ROS node registry")
                    break
                try:
                    error = self._operate_launch(name, False)
                except Exception as exc:
                    error = str(exc)
                if error:
                    errors.append(error)
        except Exception as exc:
            errors.append(str(exc))
        return self._finish_transition(", ".join(errors), MODE_IDLE)

    def _start_launch(self, name: str) -> Optional[str]:
        config = self.launches[name]
        process = self.processes[name]
        process.start()
        timeout = float(config["start_timeout"])
        deadline = time.monotonic() + timeout
        required = set(config["nodes"])
        confirming = False
        observation = "waiting for the first node registry snapshot"
        last_missing = []

        def remaining() -> float:
            if self._stop_evt.is_set():
                raise StartupStopped("Manager is shutting down")
            code = process.exit_code()
            if code is not None:
                raise StartupStopped(f"'{name}' exited during startup (exit code {code})")
            budget = deadline - time.monotonic()
            if budget <= 0:
                detail = observation
                if last_missing and observation != f"missing={last_missing}":
                    detail += f", last observed missing={last_missing}"
                raise StartupStopped(f"'{name}' not READY after {timeout:.1f}s ({detail})")
            return budget

        try:
            while True:
                while not self._refresh_lock.acquire(timeout=min(remaining(), STARTUP_CHECK_INTERVAL)):
                    pass
                try:
                    snapshot, reason = self._read_registry(remaining=remaining)
                finally:
                    self._refresh_lock.release()

                delay = ROSNODE_LIST_INTERVAL
                if snapshot is not None:
                    last_missing = sorted(required - snapshot)
                    ready = not last_missing
                    reason = "awaiting second confirmation" if ready else f"missing={last_missing}"
                else:
                    ready = False
                if not ready and reason != observation:
                    self.log.info("'%s' startup: %s", name, reason)
                observation = reason
                remaining()  # A child can exit or the deadline can pass during the query.
                if ready and confirming:
                    self.log.info("'%s' READY", name)
                    process._log_fd.write(
                        f"===== {time.strftime('%Y-%m-%d %H:%M:%S')} READY =====\n".encode()
                    )
                    return None
                confirming = ready
                if ready:
                    delay = float(config["ready_delay"])
                wake = time.monotonic() + delay
                while time.monotonic() < wake:
                    self._stop_evt.wait(min(remaining(), STARTUP_CHECK_INTERVAL,
                                            max(0.0, wake - time.monotonic())))
        except StartupStopped as exc:
            process.stop()
            return str(exc)

    # ------------------------------------------------------------------ health

    def _health_loop(self) -> None:
        while not self._stop_evt.is_set() and not rospy.is_shutdown():
            self._refresh_running_nodes()
            with self._lock:
                if not self.starting and not self.stopping:
                    previous_mode = self.mode
                    self._update_observed_state()
                    if previous_mode == MODE_ERROR:
                        self.mode = MODE_ERROR
            self._stop_evt.wait(HEALTH_POLL_INTERVAL)

    def _refresh_running_nodes(self) -> bool:
        with self._refresh_lock:
            snapshot, _ = self._read_registry()
            return snapshot is not None

    def _read_registry(
        self, remaining: Optional[Callable[[], float]] = None,
    ) -> Tuple[Optional[Set[str]], str]:
        """Return this query's node set or a failure reason. Caller holds _refresh_lock."""
        timeout = REGISTRY_QUERY_TIMEOUT
        if remaining is not None:
            timeout = min(timeout, remaining())
        started = time.monotonic()
        expires = started + timeout
        running = None
        reason = ""
        try:
            with subprocess.Popen(["rosnode", "list"], stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE) as query:
                try:
                    while True:
                        wait = expires - time.monotonic()
                        if wait <= 0:
                            reason = f"rosnode list timed out after {time.monotonic() - started:.3f}s"
                            break
                        if remaining is not None:
                            wait = min(wait, remaining(), STARTUP_CHECK_INTERVAL)
                        try:
                            out, err = query.communicate(timeout=wait)
                        except subprocess.TimeoutExpired:
                            continue
                        if query.returncode:
                            detail = err.decode("utf-8", errors="replace").strip()[:300]
                            reason = f"rosnode list exited {query.returncode}: {detail}"
                        else:
                            running = set(out.decode("utf-8", errors="replace").split())
                        break
                finally:
                    if query.poll() is None:
                        query.kill()
                        query.communicate()
        except OSError as exc:
            reason = f"cannot run rosnode list: {exc}"
        with self._running_nodes_lock:
            self._running_nodes = running if running is not None else set()
        return running, reason

    def _recover_state(self) -> None:
        """If manager itself was restarted while children are still running,
        figure out current state from rosnode list."""
        with self._lock:
            self._update_observed_state()
            if self.mode == "partial":
                self.last_error = "Recovered with external nodes running"
                self.last_error_seq += 1

    def _update_observed_state(self):
        states = [self._check_subsystem(name) for name in self.launch_order]
        self.is_active = all(state == ST_READY for state in states)
        if self.is_active:
            self.mode = MODE_READY
        elif any(states) or any(p.has_group() for p in self.processes.values()):
            self.mode = "partial"
        else:
            self.mode = MODE_IDLE

    # ------------------------------------------------------------------ status

    def _check_subsystem(self, launch_name: str) -> int:
        nodes = self.launches[launch_name].get("nodes", [])
        if not nodes:
            return ST_READY if self.processes[launch_name].is_alive() else ST_NOT_RUNNING
        with self._running_nodes_lock:
            present = sum(1 for n in nodes if n in self._running_nodes)
        if present == 0:
            return ST_NOT_RUNNING
        if present < len(nodes):
            return ST_PARTIAL
        return ST_READY

    def _build_status_msg(self) -> AutoManager:
        m = AutoManager()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = f"drone_{self.drone_id}"
        if hasattr(m, "drone_id"):
            m.drone_id = self.drone_id
        with self._lock:
            m.mode = self.mode
            m.is_active = self.is_active
            m.starting = self.starting
            if hasattr(m, "stopping"):
                m.stopping = self.stopping
            m.armed = self.armed
            m.last_error = self.last_error
            m.last_error_seq = self.last_error_seq
        m.odometry_status = 0  # not tracked yet
        m.mavros_status = self._check_subsystem("MavRos") if "MavRos" in self.launches else 0
        m.cam_driver_status = (
            self._check_subsystem("Camera_Driver") if "Camera_Driver" in self.launches else 0
        )
        m.lidar_driver_status = (
            self._check_subsystem("Lidar_Driver") if "Lidar_Driver" in self.launches else 0
        )
        m.slam_status = self._check_subsystem("LIO") if "LIO" in self.launches else 0
        m.planner_status = self._check_subsystem("Planner") if "Planner" in self.launches else 0
        m.ctrl_status = self._check_subsystem("Ctrl") if "Ctrl" in self.launches else 0
        return m

    def _publish_status(self, _evt) -> None:
        try:
            self._status_pub.publish(self._build_status_msg())
        except Exception as e:  # pylint: disable=broad-except
            self.log.error("status publish failed: %s", e)

    def _publish_status_immediate(self) -> None:
        try:
            self._status_pub.publish(self._build_status_msg())
        except Exception as e:  # pylint: disable=broad-except
            self.log.error("status publish (immediate) failed: %s", e)

    # ------------------------------------------------------------------ utility

    def _set_error(self, message: str, context: str = "") -> None:
        with self._lock:
            self.last_error_seq += 1
            self.last_error = message
            if not self.starting and not self.stopping:
                self.mode = MODE_ERROR
        self.log.error("[%s] %s (seq=%d)", context, message, self.last_error_seq)
        self._publish_status_immediate()

    def _format_mavros_state(self) -> str:
        with self._lock:
            if not self._mavros_state_seen:
                return (
                    f"mavros topic={self.mavros_state_topic} state=not_received "
                    "armed=unknown"
                )
            age_text = "unknown"
            if self.mavros_state_rx_time is not None:
                age_text = f"{max(0.0, time.time() - self.mavros_state_rx_time):.2f}s"
            return (
                f"mavros topic={self.mavros_state_topic} "
                f"connected={self.mavros_connected} armed={self.armed} "
                f"guided={self.mavros_guided} manual_input={self.mavros_manual_input} "
                f"mode={self.mavros_mode!r} system_status={self.mavros_system_status} "
                f"stamp={self.mavros_state_stamp} rx_age={age_text}"
            )

    def _is_mavros_state_fresh(self) -> bool:
        with self._lock:
            if not self._mavros_state_seen or self.mavros_state_rx_time is None:
                return False
            return time.time() - self.mavros_state_rx_time <= MAVROS_STATE_MAX_AGE_SEC

    def _shutdown_hook(self) -> None:
        self.log.info("ROS shutdown received; tearing down children")
        with self._admission_lock:
            self._stop_evt.set()
        with self._operation_lock:
            self._cleanup_children()

    def _cleanup_children(self):
        for name in reversed(self.launch_order):
            try:
                self.processes[name].stop(grace_sec=2.0)
            except Exception:
                pass


# ----- entrypoint ------------------------------------------------------------


def main() -> int:
    try:
        NodeManager()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except SystemExit:
        raise
    except Exception as e:  # pylint: disable=broad-except
        rospy.logfatal(f"spikive_manager crashed: {e!r}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
