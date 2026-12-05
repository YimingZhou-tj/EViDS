import hashlib
import json
import os
import re
from dataclasses import replace

from cosim_config import ConfigError


_MACRO = re.compile(r"\$\(([^)]+)\)\$")


def _expand(value, macros):
    result = value
    for _ in range(20):
        updated = _MACRO.sub(lambda match: macros.get(match.group(1), match.group(0)), result)
        if updated == result:
            break
        result = updated
    if _MACRO.search(result):
        raise ConfigError("Unresolved CarSim macro: {}".format(result))
    return result


def discover_run(simfile, solver_dll=""):
    simfile = os.path.abspath(simfile)
    if not os.path.isfile(simfile):
        raise ConfigError("CarSim simfile does not exist: {}".format(simfile))
    macros, values = {}, {}
    with open(simfile, "r", encoding="utf-8") as stream:
        for raw in stream:
            parts = raw.strip().split(None, 2)
            if not parts:
                continue
            key = parts[0].upper()
            if key == "SET_MACRO" and len(parts) == 3:
                macros[parts[1].replace("$(", "").replace(")$", "")] = parts[2]
            elif key in {"DATADIR", "DLLFILE", "INPUT", "VEHICLE_CODE"} and len(parts) >= 2 and key not in values:
                values[key] = " ".join(parts[1:])
    missing = {"INPUT"}.difference(values)
    if missing:
        raise ConfigError("CarSim simfile missing: {}".format(", ".join(sorted(missing))))
    data_dir = os.path.abspath(
        _expand(values.get("DATADIR", os.path.dirname(simfile)), macros).rstrip("\\/")
    )
    source = _expand(values["INPUT"], macros)
    source = os.path.abspath(source if os.path.isabs(source) else os.path.join(data_dir, source))
    # full_cosim_config中显式指定的64位DLL优先。CarSim Browser可能在
    # 每次生成simfile时重新写入32位DLLFILE，不能让它覆盖64位Python配置。
    solver_value = solver_dll or values.get("DLLFILE", "")
    if not solver_value:
        raise ConfigError(
            "CarSim simfile has no DLLFILE; configure run_source.solver_dll for CarSim 2019"
        )
    solver = os.path.abspath(_expand(solver_value, macros))
    uuid = macros.get("ROOT_FILE_NAME", os.path.basename(os.path.dirname(source)))
    for path, label in ((source, "Run_all.par"), (solver, "solver DLL")):
        if not os.path.isfile(path):
            raise ConfigError("Discovered {} does not exist: {}".format(label, path))
    if os.path.basename(os.path.dirname(source)).lower() != uuid.lower():
        raise ConfigError("Run UUID does not match INPUT path")
    return {
        "source_simfile": simfile,
        "source_run_all": source,
        "baseline_uuid": uuid,
        "solver_dll": solver,
        "vehicle_code": _expand(values.get("VEHICLE_CODE", ""), macros),
    }


def file_hash(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_manifest(path, discovered, runtime_run_all):
    data = dict(discovered)
    data["runtime_run_all"] = os.path.abspath(runtime_run_all)
    data["run_all_sha256"] = file_hash(runtime_run_all)
    with open(path, "w", encoding="utf-8", newline="\n") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
    return data


def resolve_runtime_config(config, manifest_path):
    with open(manifest_path, "r", encoding="utf-8") as stream:
        manifest = json.load(stream)
    if file_hash(manifest["runtime_run_all"]) != manifest["run_all_sha256"]:
        raise ConfigError("runtime Run_all.par does not match run_manifest.json; run prepare_run.py again")
    return replace(config, solver_dll=manifest["solver_dll"], source_run_all=manifest["source_run_all"], baseline_uuid=manifest["baseline_uuid"]), manifest
