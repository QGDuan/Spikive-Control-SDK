"""Fault injection for Manager startup. Only local fixture processes are launched."""
import importlib.util
import logging
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch


source = Path(__file__).resolve().parents[1] / "scripts" / "node_manager.py"
spec = importlib.util.spec_from_file_location("manager_under_test", source)
sdk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sdk)


class StartupReadiness(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.steps = self.root / "steps"
        self.calls = self.root / "calls"
        cli = self.root / "rosnode"
        cli.write_text("""#!/usr/bin/python3
from pathlib import Path
import sys, time
root = Path(__file__).parent
steps = (root / 'steps').read_text().splitlines()
calls = root / 'calls'
index = len(calls.read_bytes()) if calls.exists() else 0
with calls.open('ab') as f:
    f.write(b'x')
step = steps[min(index, len(steps) - 1)]
if step == 'hang':
    time.sleep(30)
if step == 'error':
    sys.exit('fixture registry unavailable')
print('/a')
if step != 'partial':
    print('/b')
""")
        cli.chmod(0o755)
        env = patch.dict(os.environ, PATH=str(self.root) + os.pathsep + os.environ["PATH"])
        env.start()
        self.addCleanup(env.stop)
        interval = patch.object(sdk, "ROSNODE_LIST_INTERVAL", 0.025)
        interval.start()
        self.addCleanup(interval.stop)
        self.manager = object.__new__(sdk.NodeManager)
        m = self.manager
        m.log = logging.getLogger("readiness-test")
        m._stop_evt = threading.Event()
        m._refresh_lock = threading.Lock()
        m._running_nodes_lock = threading.Lock()
        m._running_nodes = set()
        self.cfg = dict(nodes=["/a", "/b"], start_timeout=6, ready_delay=0)
        m.launches = {"Planner": self.cfg}
        self.proc = sdk.ManagedProcess("Planner", "exec sleep 60", str(self.root / "process.log"), m.log)
        m.processes = {"Planner": self.proc}
        self.addCleanup(self.proc.stop)

    def start(self, *steps):
        self.steps.write_text("\n".join(steps))
        return self.manager._start_launch("Planner")

    def test_second_query_times_out_then_recovers(self):
        with self.assertLogs(self.manager.log, level="INFO") as logs:
            self.assertIsNone(self.start("full", "hang", "full", "full"))
        self.assertEqual(len(self.calls.read_bytes()), 4)
        self.assertTrue(self.proc.is_alive())
        self.assertIn("timed out", " ".join(logs.output))
        self.assertNotIn("Stopping", " ".join(logs.output))

    def test_nonzero_and_partial_each_reset_confirmation(self):
        with self.assertLogs(self.manager.log, level="INFO") as logs:
            self.assertIsNone(self.start("full", "error", "full", "partial", "full", "full"))
        self.assertEqual(len(self.calls.read_bytes()), 6)
        self.assertIn("fixture registry unavailable", " ".join(logs.output))
        self.assertIn("/b", " ".join(logs.output))

    def test_missing_node_at_deadline(self):
        self.cfg["start_timeout"] = .4
        self.assertIn("/b", self.start("partial"))
        self.assertFalse(self.proc.has_group())

    def test_health_cache_replacement_cannot_change_startup_snapshot(self):
        manager = self.manager

        class RefreshLock:
            def acquire(self, timeout=-1):
                return True

            def release(self):
                # Model a health refresh publishing a failed query immediately after unlock.
                with manager._running_nodes_lock:
                    manager._running_nodes = set()

            def __enter__(self):
                self.acquire()

            def __exit__(self, *args):
                self.release()

        manager._refresh_lock = RefreshLock()
        self.cfg["start_timeout"] = 1
        self.assertIsNone(self.start("full"))
        self.assertEqual(len(self.calls.read_bytes()), 2)
        self.assertTrue(self.proc.is_alive())

    def test_confirmation_delay_respects_startup_deadline(self):
        self.cfg.update(start_timeout=.3, ready_delay=2)
        started = time.monotonic()
        self.assertIn("awaiting second confirmation", self.start("full"))
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertFalse(self.proc.has_group())

    def test_exit_during_query(self):
        self.proc.cmd = "sleep .2; exit 17"
        started = time.monotonic()
        self.assertIn("17", self.start("hang"))
        self.assertLess(time.monotonic() - started, 1.5)

    def test_shutdown_during_query(self):
        timer = threading.Timer(.2, self.manager._stop_evt.set)
        timer.start()
        self.addCleanup(timer.join)
        started = time.monotonic()
        self.assertIn("shutting down", self.start("hang"))
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertFalse(self.proc.has_group())

    def test_refresh_lock_counts_against_budget(self):
        self.cfg["start_timeout"] = .25
        lock = self.manager._refresh_lock
        lock.acquire()
        timer = threading.Timer(1.5, lock.release)
        timer.start()
        self.addCleanup(timer.join)
        started = time.monotonic()
        self.assertIn("not READY", self.start("full"))
        self.assertLess(time.monotonic() - started, 1)
        self.assertFalse(self.calls.exists())
