"""Exercise GOS mapping argument handling without Docker or robot access."""

from pathlib import Path
import subprocess

import pytest


def run_mapping(tmp_path, *args):
    # Use the actual command generator. The inner shell sees only scratch
    # paths, and records the exact nohup arguments instead of launching ROS.
    functions = Path(__file__).with_name("m20_gos.sh").read_text().split('SUBCMD="', 1)[0]
    stubs = r"""
ensure_container() { :; }
ensure_imu_relay() { :; }
stop_workloads() { :; }
run_in_container() {
    local cmd="${1//\/ws\/data/$PWD}"
    cmd="${cmd//\/ws\/SCAN-Planner-Ros2/$PWD}"
    nohup() { printf '%s\n' "$@"; }
    sleep() { wait; }
    kill() { [[ "$1" == "-0" ]]; }
    eval "$cmd"
}
cmd_map_start "$@"
"""
    return subprocess.run(["bash", "-s", "--", *args], cwd=tmp_path, input=functions + stubs,
                          capture_output=True, text=True)


@pytest.mark.parametrize("installed", [False, True])
@pytest.mark.parametrize("mode", ["lite", "off", "raw"])
def test_mapping_topics(tmp_path, installed, mode):
    logs = tmp_path / "logs"
    logs.mkdir()
    if installed:
        step0 = tmp_path / "install/scan_planner/share/scan_planner/launch/step0_mapping.launch.py"
        step0.parent.mkdir(parents=True)
        step0.touch()
    args = [] if mode == "lite" else ["--bag", mode]
    result = run_mapping(tmp_path, "trial", *args)
    assert result.returncode == 0, result.stderr
    launch = (logs / "step0_mapping.log").read_text().splitlines()
    assert ("record_bag:=false" if installed else "save_map:=true") in launch
    path = (logs / ".active_bag_path").read_text().strip()
    cmd = (logs / "step0_bag.log").read_text().splitlines()
    if mode == "off":
        assert not path and "record" not in cmd
        return
    assert path.endswith("_" + mode)
    topics = ["/m20/imu", "/lio/odom"] + (["/LIDAR/POINTS"] if mode == "raw" else [])
    assert cmd == ["python3", "scripts/m20_cpu.py", "ros2", "bag", "record", "-o", path, *topics]


@pytest.mark.parametrize("args", [["--bag"], ["--bag", "all"], ["site", "two"], ["--bog", "off"]])
def test_invalid_args_fail_before_mapping(tmp_path, args):
    assert run_mapping(tmp_path, *args).returncode == 2
    assert not list(tmp_path.iterdir())


def test_recorder_restores_sigint_for_map_stop(tmp_path):
    # Reproduce SIG_IGN inherited from a non-interactive background shell.
    fake = tmp_path / "ros2"
    fake.write_text("#!/usr/bin/env python3\nimport signal\n"
                    "assert signal.getsignal(signal.SIGINT) != signal.SIG_IGN\n")
    fake.chmod(0o755)
    launcher = Path(__file__).with_name("m20_cpu.py").resolve()
    subprocess.run(["bash", "-c", 'trap "" INT; M20_CPU_PROFILE=off exec python3 "$1" "$2" bag record',
                    "recorder", str(launcher), str(fake)], check=True)
