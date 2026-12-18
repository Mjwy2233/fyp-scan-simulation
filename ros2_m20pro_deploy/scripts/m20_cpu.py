"""GOS launch prefix and /proc diagnostics. Works without ROS or psutil."""

import os
from pathlib import Path
import signal
import sys
import time


ROLES = {
    "super_lio_node": "lio", "relocation_node": "lio",
    "scan_planner_node": "planner",
    "closed_loop_controller": "control", "twist_to_nav_cmd_bridge.py": "control",
    "m20_imu_relay.py": "control",
    "base_link_cloud_filter_node": "sense", "dual_lidar_fusion_node": "sense",
    "map_route_editor.py": "aux", "map_pub": "aux", "odom_to_tf.py": "aux",
    "reference_path_publisher.py": "aux", "goal_3d_bridge.py": "aux",
    "route_recorder.py": "aux", "ros2 bag record": "aux",
}
LIMITS = ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS",
          "NUMEXPR_NUM_THREADS", "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS")


def program(argv):
    if not argv:
        return ""
    name = os.path.basename(argv[0])
    if name.startswith("python") and len(argv) > 1:
        return program(argv[1:])
    if name == "ros2" and argv[1:3] == ["bag", "record"]:
        return "ros2 bag record"
    return name


def pools(allowed, profile):
    if profile not in ("split", "shared", "off"):
        raise ValueError("M20_CPU_PROFILE must be split, shared or off")
    cpus = sorted(allowed)
    if profile != "split" or len(cpus) < 4:
        return {role: set(cpus) for role in sorted(set(ROLES.values()))}

    # Prefer the upper four CPUs on a full RK3588 mask. Never widen the
    # inherited mask. Auxiliary work shares non-control CPUs on a 4-CPU GOS.
    return {"lio": set(cpus[-4:-2]), "planner": {cpus[-2]}, "control": {cpus[-1]},
            "sense": set(cpus[-4:-1]), "aux": set(cpus[:-4] or cpus[:-1])}


def fmt(cpus):
    return ",".join(map(str, sorted(cpus)))


def launch(argv, profile):
    name = program(argv)
    # A non-interactive Bash background job inherits SIG_IGN for SIGINT.
    # Restore the default before exec so ros2 bag can flush on map-stop.
    if name == "ros2 bag record":
        signal.signal(signal.SIGINT, signal.SIG_DFL)
    role = ROLES.get(name)
    if role and profile != "off":
        allowed = os.sched_getaffinity(0)
        target = pools(allowed, profile)[role]
        if target != allowed:
            os.sched_setaffinity(0, target)
        current = os.sched_getaffinity(0)
        if current != target:
            raise RuntimeError(f"{name} expected CPUs {target}, got {current}")
        # Before exec, so DDS, BLAS and worker threads inherit this policy.
        os.environ.update(dict.fromkeys(LIMITS, "1"))
        print(f"[M20 CPU] {name} {role} pid={os.getpid()} allowed={fmt(current)} "
              f"math_threads=1 profile={profile}", flush=True)
    os.execvp(argv[0], argv)


def snapshot():
    result = {}
    for path in Path("/proc").glob("[0-9]*"):
        try:
            name = program(os.fsdecode((path / "cmdline").read_bytes()).split("\0"))
            if name not in ROLES:
                continue
            fields = (path / "stat").read_text().rsplit(")", 1)[1].split()
            result[(int(path.name), name, fields[19])] = int(fields[11]) + int(fields[12])
        except (OSError, IndexError, ValueError):
            continue
    return result


def report(profile):
    allowed = os.sched_getaffinity(0)
    plan = pools(allowed, profile)
    print(f"Container allowed={fmt(allowed)}  requested={profile}  "
          "CPU% per logical core, sampled over ~1 s")
    if len(allowed) < 4 and profile == "split":
        print("Fewer than four CPUs available. Keeping inherited affinity.")
    print("Planned:", "  ".join(f"{k}={fmt(v)}" for k, v in plan.items()))
    start = time.monotonic()
    before = snapshot()
    time.sleep(1)
    after = snapshot()
    ticks = os.sysconf("SC_CLK_TCK") * (time.monotonic() - start)
    print("   PID   CPU%  TIDs  masks (all threads)     program")
    for key, total in sorted(after.items()):
        pid, name, _ = key
        masks = []
        for task in Path(f"/proc/{pid}/task").glob("[0-9]*"):
            try:
                masks.append(os.sched_getaffinity(int(task.name)))
            except OSError:
                continue
        actual = " | ".join(sorted(set(map(fmt, masks)))) or "?"
        mismatch = any(not m <= plan[ROLES[name]] for m in masks)
        usage = f"{100 * (total - before[key]) / ticks:.1f}" if key in before else "-"
        print(f"{pid:6} {usage:>6} {len(masks):5}  {actual:23} {name}"
              + ("  [outside planned CPUs]" if mismatch else ""))
    if not after:
        print("No M20 workloads found.")


if __name__ == "__main__":
    mode = os.environ.get("M20_CPU_PROFILE", "split")
    if sys.argv[1:] == ["--report"]:
        report(mode)
    elif len(sys.argv) > 1:
        launch(sys.argv[1:], mode)
    else:
        sys.exit("usage: m20_cpu.py --report | COMMAND [ARG ...]")
