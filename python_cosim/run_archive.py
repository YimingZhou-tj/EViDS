"""记录本次运行的配置、来源和实际求解时间。"""

import copy
import datetime
import json
import math
import os
import platform
import re
import subprocess
import tempfile
from pathlib import Path

from run_discovery import file_hash


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def create_run_root(config_path):
    parent = Path(config_path).absolute().parent / "outputs" / "runs"
    parent.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    # mkdtemp 原子化分配目录，同时启动的进程也不会复用对方的运行文件。
    return Path(tempfile.mkdtemp(prefix=stamp + "_", dir=str(parent)))


def write_json(path, data):
    path = Path(path)
    # 每个运行目录独立分配。原子替换让读取中的 manifest 始终为完整 JSON。
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
    os.replace(str(temporary), str(path))


def _code_revision():
    here = Path(__file__).resolve().parent

    def git(*args):
        return subprocess.check_output(
            ["git", *args], cwd=str(here), stderr=subprocess.DEVNULL,
            encoding="utf-8", errors="replace", timeout=5,
        ).strip()

    try:
        # 防止从源码 ZIP 运行时误记上层无关仓库的提交号。
        git("ls-files", "--error-unmatch", "--", Path(__file__).name)
        return {
            "commit": git("rev-parse", "HEAD"),
            "dirty": bool(git("status", "--porcelain", "--untracked-files=normal")),
        }
    except (OSError, subprocess.SubprocessError):
        return {"commit": None, "dirty": None}


def describe_run(root, config_path, snapshot, raw_config, config, duration_override,
                 publish, route, started_at):
    snapshot_path = root / "runtime" / "config.original.json"
    snapshot_path.write_bytes(snapshot)
    effective = copy.deepcopy(raw_config)
    if "timing" in effective:
        effective["timing"].update(
            duration_s=config.duration_s, control_step_s=config.control_step_s,
            record_step_s=config.record_step_s,
        )
        effective["run_source"].update(
            carsim_simfile=config.carsim_simfile, solver_dll=config.solver_dll,
            strip_external_io=config.strip_external_io,
        )
    else:
        effective.update(duration_s=config.duration_s, solver_dll=config.solver_dll)
    return {
        "schema_version": 1,
        "run_id": root.name,
        "route": route,
        "started_at_utc": started_at,
        "configuration_file": os.path.abspath(config_path),
        "configuration_snapshot": "runtime/config.original.json",
        "configuration_sha256": file_hash(str(snapshot_path)),
        "effective_config": effective,
        "cli_overrides": {
            "duration_s": duration_override, "publish_results": bool(publish),
        },
        "code": _code_revision(),
        "tools": {
            "python_version": platform.python_version(),
            "carsim_version": None,
            "carla_client_version": None,
            "carla_server_version": None,
        },
        "paths": {
            "run_directory": str(root), "simfile": "runtime/baseline.sim",
            "runtime_run_all": "runtime/Run_all.par", "manifest": "runtime/run_manifest.json",
            "native_results": "outputs/baseline.vs", "native_result_data": "outputs/baseline.vsb",
            "native_log": "outputs/baseline_log.txt",
            "native_echo": "outputs/baseline_echo.par", "native_final": "outputs/baseline_end.par",
        },
    }


def duration_summary(requested, start, end, stop_reason, wall_elapsed):
    # 用求解器时钟计算经过的仿真时间，包含探测积分，也覆盖未落在记录采样点的尾段。
    actual = end - start
    complete = actual >= requested or math.isclose(actual, requested, rel_tol=1e-9, abs_tol=1e-12)
    if stop_reason == "step_budget" and complete:
        stop_reason = "requested_duration"
    return {
        "requested_duration_s": requested,
        "solver_start_time_s": start,
        "solver_end_time_s": end,
        "actual_duration_s": actual,
        "stop_reason": stop_reason,
        "completed_requested_duration": complete,
        "wall_elapsed_s": wall_elapsed,
        "real_time_factor": actual / wall_elapsed if wall_elapsed > 0 else None,
    }


def native_solver_version(root):
    # 兼容没有 Windows 文件版本资源的旧 DLL。只采用求解器自己写出的版本行。
    for filename in ("baseline_log.txt", "baseline_echo.par"):
        path = root / "outputs" / filename
        if path.is_file():
            with path.open(encoding="utf-8", errors="replace") as stream:
                for line in stream:
                    match = re.search(r"\bCarSim(?:\s+(?:version|solver))?\s+(20\d\d(?:\.\d+)+)\b", line, re.I)
                    if match:
                        return match.group(1)
    return None


def finish_archive(root, manifest, summary, summary_path=None):
    manifest["tools"]["carsim_version"] = native_solver_version(root)
    manifest["run_summary"] = summary
    manifest["status"] = summary["status"]
    manifest["finished_at_utc"] = utc_now()
    if summary_path is not None:
        manifest["paths"]["summary"] = Path(summary_path).relative_to(root).as_posix()
        write_json(summary_path, summary)
    write_json(root / "runtime" / "run_manifest.json", manifest)
