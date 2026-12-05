import argparse
import os
import shutil

from cosim_config import read_config
from run_archive import create_run_root, describe_run, utc_now, write_json
from run_discovery import discover_run, resolve_runtime_config, write_manifest


def _require_inside(project_root, path):
    project = os.path.abspath(project_root)
    candidate = os.path.abspath(path)
    if os.path.commonpath([project, candidate]) != project:
        raise ValueError("Generated path escapes project root: {}".format(candidate))
    return candidate


def _copy_run_all(source, destination, strip_external_io=False):
    """复制Run_all，并按需移除旧Simulink I/O声明。

    此操作必须可重复执行：CarSim可能在Python运行后把已经移除外部端口的
    Run_all重新生成为当前Run。此时没有可删除的声明是正常状态，不应报错。
    """
    if not strip_external_io:
        shutil.copy2(source, destination)
        return
    removed = 0
    with open(source, "r", encoding="utf-8") as input_stream:
        lines = input_stream.readlines()
    with open(destination, "w", encoding="utf-8", newline="\n") as output_stream:
        for line in lines:
            keyword = line.strip().split(None, 1)[0].upper() if line.strip() else ""
            # 仅修改项目内运行副本；原CarSim工况和Run_all.par保持不变。
            if keyword in {"IMPORT", "EXPORT", "PORTS_IMP", "PORTS_EXP"}:
                removed += 1
                continue
            output_stream.write(line.rstrip("\r\n") + "\n")
    return removed


def prepare_run(config, project_root):
    project = os.path.abspath(project_root)
    runtime_dir = _require_inside(project, os.path.join(project, "runtime"))
    outputs_dir = _require_inside(project, os.path.join(project, "outputs"))
    os.makedirs(runtime_dir, exist_ok=True)
    os.makedirs(outputs_dir, exist_ok=True)

    discovered = discover_run(config.carsim_simfile, config.solver_dll) if config.carsim_simfile else {
        "source_simfile": "", "source_run_all": config.source_run_all,
        "baseline_uuid": config.baseline_uuid, "solver_dll": config.solver_dll,
    }
    copied_run = _require_inside(project, os.path.join(runtime_dir, "Run_all.par"))
    simfile = _require_inside(project, os.path.join(runtime_dir, "baseline.sim"))
    _copy_run_all(
        discovered["source_run_all"], copied_run,
        strip_external_io=getattr(config, "strip_external_io", False),
    )

    entries = [
        ("INPUT", copied_run),
        ("ECHO", os.path.join(outputs_dir, "baseline_echo.par")),
        ("FINAL", os.path.join(outputs_dir, "baseline_end.par")),
        ("LOGFILE", os.path.join(outputs_dir, "baseline_log.txt")),
        ("ERDFILE", os.path.join(outputs_dir, "baseline.vs")),
    ]
    lines = ["SIMFILE"]
    for keyword, path in entries:
        lines.append("{} {}".format(keyword, _require_inside(project, path)))
    if discovered.get("vehicle_code"):
        lines.append("VEHICLE_CODE {}".format(discovered["vehicle_code"]))
    lines.append("END")
    with open(simfile, "w", encoding="utf-8", newline="\n") as stream:
        stream.write("\n".join(lines) + "\n")
    write_manifest(os.path.join(runtime_dir, "run_manifest.json"), discovered, copied_run)
    return simfile


def main(argv=None):
    parser = argparse.ArgumentParser(description="Prepare an isolated CarSim run")
    parser.add_argument("--config", default="config.json")
    args = parser.parse_args(argv)
    config, raw_config, snapshot = read_config(args.config)
    _, simfile, _, _ = prepare_archived_run(config, args.config, raw_config, snapshot, route="prepare")
    print("Prepared Run_all.par and Simfile: {}".format(simfile))
    return 0


def prepare_archived_run(config, config_path, raw_config, snapshot, route,
                         duration_override=None, publish=False):
    started_at = utc_now()
    run_root = create_run_root(config_path)
    simfile = prepare_run(config, run_root)
    manifest_path = run_root / "runtime" / "run_manifest.json"
    config, manifest = resolve_runtime_config(config, manifest_path)
    manifest.update(describe_run(
        run_root, config_path, snapshot, raw_config, config, duration_override,
        publish, route, started_at,
    ))
    manifest["status"] = "prepared"
    write_json(manifest_path, manifest)
    return run_root, simfile, config, manifest


if __name__ == "__main__":
    raise SystemExit(main())
