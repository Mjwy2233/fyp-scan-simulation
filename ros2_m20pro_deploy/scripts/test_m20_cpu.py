"""Host-independent CPU plan tests plus a real Linux exec/affinity check."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

import m20_cpu as policy


def test_standard_mask():
    plan = policy.pools({4, 5, 6, 7}, "split")
    assert plan == dict(lio={4, 5}, planner={6}, control={7},
                        aux={4, 5, 6}, sense={4, 5, 6})
    assert policy.program(["/usr/bin/python3", "/src/route_recorder.py"]) == "route_recorder.py"
    assert policy.program(["/opt/ros/bin/ros2", "bag", "record"]) == "ros2 bag record"
    assert policy.program(["bash", "-c", "ros2 bag record"]) not in policy.ROLES


def test_restricted_and_non_contiguous_masks():
    for mask in ({2, 4}, {1, 2, 5, 6}, set(range(8))):
        for mode in ("split", "shared", "off"):
            plan = policy.pools(mask, mode)
            assert all(cpus and cpus <= mask for cpus in plan.values())
            if mode != "split" or len(mask) < 4:
                assert all(cpus == mask for cpus in plan.values())
            else:
                assert all(cpus.isdisjoint(plan["control"]) for role, cpus in plan.items()
                           if role != "control")
    assert policy.pools(set(range(8)), "split")["aux"] == {0, 1, 2, 3}
    with pytest.raises(ValueError):
        policy.pools({4, 5, 6, 7}, "typo")


@pytest.mark.skipif(not hasattr(os, "sched_getaffinity"), reason="Linux only")
@pytest.mark.parametrize("mode", ["split", "shared", "off"])
def test_exec_inherits_affinity_and_thread_limit(tmp_path, mode):
    probe = tmp_path / "m20_imu_relay.py"
    probe.write_text("import os, json, threading\n"
                     "def probe(): print(json.dumps([sorted(os.sched_getaffinity(0)), "
                     "os.getenv('OPENBLAS_NUM_THREADS')]))\n"
                     "threading.Thread(target=probe).start()\n")
    output = subprocess.check_output(
        [sys.executable, policy.__file__, sys.executable, str(probe)],
        env=dict(os.environ, M20_CPU_PROFILE=mode, OPENBLAS_NUM_THREADS="3"), text=True)
    mask, limit = json.loads(output.splitlines()[-1])
    assert mask == sorted(policy.pools(os.sched_getaffinity(0), mode)["control"])
    assert limit == ("3" if mode == "off" else "1")


def test_live_requires_explicit_map():
    script = Path(__file__).with_name("m20_gos.sh")
    # No ROS startup or Docker access is permitted by this test.
    functions = script.read_text().split('SUBCMD="', 1)[0]
    stubs = """
ensure_container() { exit 9; }
run_in_container() { exit 9; }
cmd_nav live
"""
    result = subprocess.run(["bash"], input=functions + stubs, capture_output=True, text=True)
    assert result.returncode == 2 and "explicit field map" in result.stderr
