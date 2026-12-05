import datetime
import json
import os
import shutil
import tempfile


class PublishError(RuntimeError):
    pass


def _require_file(path, label):
    absolute = os.path.abspath(path)
    if not os.path.isfile(absolute):
        raise PublishError("{} does not exist: {}".format(label, absolute))
    return absolute


def _read_simfile_paths(simfile):
    values = {}
    with open(simfile, "r", encoding="utf-8") as stream:
        for raw_line in stream:
            line = raw_line.strip()
            if not line or line.startswith(("!", "#")):
                continue
            parts = line.split(None, 1)
            if len(parts) == 2 and parts[0].upper() in {"INPUT", "ERDFILE"}:
                keyword = parts[0].upper()
                if keyword in values:
                    raise PublishError("Simfile has multiple {} entries".format(keyword))
                values[keyword] = parts[1].strip().strip('"')
    missing = {"INPUT", "ERDFILE"}.difference(values)
    if missing:
        raise PublishError(
            "Simfile missing: {}".format(", ".join(sorted(missing)))
        )
    return values["INPUT"], values["ERDFILE"]


def _backup_path(run_dir, now):
    timestamp = now.strftime("%Y%m%d_%H%M%S_%f")
    return os.path.join(run_dir, "PythonPublishBackup", timestamp)


def _write_published_vs(source, target, baseline_uuid):
    try:
        with open(source, "r", encoding="utf-8") as stream:
            header = json.load(stream)
        header["VsChannelGroup"]["Input File"] = os.path.join(
            "Results", baseline_uuid, "LastRun.vs"
        )
        with open(target, "w", encoding="utf-8", newline="\n") as stream:
            json.dump(header, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
    except (KeyError, OSError, ValueError, TypeError) as exc:
        raise PublishError("Cannot update VS result header: {}".format(exc))


def publish_results(simfile, source_run_all, baseline_uuid, now=None):
    simfile = _require_file(simfile, "simfile")
    source_run_all = _require_file(source_run_all, "source_run_all")
    input_path, result_vs = _read_simfile_paths(simfile)
    input_path = _require_file(input_path, "Simfile INPUT")
    result_vs = _require_file(result_vs, "Simfile ERDFILE")
    result_root, result_extension = os.path.splitext(result_vs)
    if result_extension.lower() != ".vs":
        raise PublishError("ERDFILE must use .vs output: {}".format(result_vs))
    result_vsb = _require_file(result_root + ".vsb", "result VSB")

    run_dir = os.path.dirname(source_run_all)
    if os.path.basename(run_dir).lower() != str(baseline_uuid).lower():
        raise PublishError(
            "baseline_uuid {} does not match result directory {}".format(
                baseline_uuid, os.path.basename(run_dir)
            )
        )

    sources = {
        "LastRun_all.par": input_path,
        "LastRun.vs": result_vs,
        "LastRun.vsb": result_vsb,
    }
    targets = {name: os.path.join(run_dir, name) for name in sources}
    backup_dir = _backup_path(run_dir, now or datetime.datetime.now())
    os.makedirs(backup_dir, exist_ok=False)

    for name, target in targets.items():
        if os.path.isfile(target):
            shutil.copy2(target, os.path.join(backup_dir, name))

    staging_dir = tempfile.mkdtemp(prefix=".python_publish_", dir=run_dir)
    replaced = []
    try:
        staged = {}
        for name, source in sources.items():
            staged[name] = os.path.join(staging_dir, name)
            if name == "LastRun.vs":
                _write_published_vs(source, staged[name], baseline_uuid)
            else:
                shutil.copy2(source, staged[name])
        for name in ("LastRun_all.par", "LastRun.vs", "LastRun.vsb"):
            os.replace(staged[name], targets[name])
            replaced.append(name)
    except Exception as exc:
        for name in replaced:
            backup = os.path.join(backup_dir, name)
            target = targets[name]
            try:
                if os.path.isfile(backup):
                    restore = os.path.join(staging_dir, "restore_" + name)
                    shutil.copy2(backup, restore)
                    os.replace(restore, target)
                elif os.path.exists(target):
                    os.remove(target)
            except OSError:
                pass
        raise PublishError("Cannot publish CarSim results: {}".format(exc))
    finally:
        shutil.rmtree(staging_dir, ignore_errors=True)

    return {
        "run_results_dir": os.path.abspath(run_dir),
        "backup_dir": os.path.abspath(backup_dir),
        "last_run_vs": os.path.abspath(targets["LastRun.vs"]),
        "last_run_vsb": os.path.abspath(targets["LastRun.vsb"]),
        "last_run_all": os.path.abspath(targets["LastRun_all.par"]),
    }
