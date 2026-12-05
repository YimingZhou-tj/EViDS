import json
import os
import warnings
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class CosimConfig:
    required_python_env: str
    carsim_simfile: str
    duration_s: float
    control_step_s: float
    record_step_s: float
    controller_module: str
    controller_class: str
    controller_parameters: Mapping[str, object]
    imports: Mapping[str, Mapping[str, object]]
    outputs: Mapping[str, Mapping[str, object]]
    solver_dll: str = ""
    source_run_all: str = ""
    baseline_uuid: str = ""
    signals: Mapping[str, str] = None
    steering_amplitude_deg: float = 0.0
    steering_frequency_hz: float = 0.0
    strip_external_io: bool = False


def _absolute(value):
    return os.path.abspath(os.path.expandvars(os.path.expanduser(str(value))))


def _freeze_specs(specs):
    return MappingProxyType({name: MappingProxyType(dict(spec)) for name, spec in specs.items()})


def _new_config(data):
    timing = data["timing"]
    controller = data["controller"]
    duration = float(timing["duration_s"])
    control_step = float(timing["control_step_s"])
    record_step = float(timing.get("record_step_s", control_step))
    if min(duration, control_step, record_step) <= 0:
        raise ConfigError("duration and timing values must be positive")
    imports, outputs = dict(data["imports"]), dict(data["outputs"])
    if not imports or not outputs:
        raise ConfigError("imports and outputs must not be empty")
    legacy_signals = MappingProxyType({
        "steering_import": imports.get("steering", {}).get("carsim_name", ""),
        "speed": outputs.get("speed_mps", {}).get("carsim_name", ""),
        "x": outputs.get("x_m", {}).get("carsim_name", ""),
        "y": outputs.get("y_m", {}).get("carsim_name", ""),
        "yaw_rate": outputs.get("yaw_rate_rad_s", {}).get("carsim_name", ""),
    })
    parameters = dict(controller.get("parameters", {}))
    solver = _absolute(data["run_source"].get("solver_dll", "")) if data["run_source"].get("solver_dll") else ""
    if solver and not os.path.isfile(solver):
        raise ConfigError("solver_dll does not exist: {}".format(solver))
    return CosimConfig(
        required_python_env=str(data["required_python_env"]),
        carsim_simfile=_absolute(data["run_source"]["carsim_simfile"]),
        duration_s=duration, control_step_s=control_step, record_step_s=record_step,
        controller_module=str(controller["module"]), controller_class=str(controller["class"]),
        controller_parameters=MappingProxyType(dict(controller.get("parameters", {}))),
        imports=_freeze_specs(imports), outputs=_freeze_specs(outputs), solver_dll=solver,
        signals=legacy_signals,
        steering_amplitude_deg=float(parameters.get("amplitude_deg", 0.0)),
        steering_frequency_hz=float(parameters.get("frequency_hz", 0.0)),
        strip_external_io=bool(data["run_source"].get("strip_external_io", False)),
    )


def _legacy_config(data):
    warnings.warn("legacy config format is deprecated", DeprecationWarning)
    signals = dict(data["signals"])
    required = {"steering_import", "speed", "x", "y", "yaw_rate"}
    missing = required.difference(signals)
    if missing:
        raise ConfigError("signals missing: {}".format(", ".join(sorted(missing))))
    duration, amplitude, frequency = float(data["duration_s"]), float(data["steering_amplitude_deg"]), float(data["steering_frequency_hz"])
    if min(duration, amplitude, frequency) <= 0:
        raise ConfigError("duration and controller values must be positive")
    source, solver = _absolute(data["source_run_all"]), _absolute(data["solver_dll"])
    for value, label in ((source, "source_run_all"), (solver, "solver_dll")):
        if not os.path.isfile(value):
            raise ConfigError("{} does not exist: {}".format(label, value))
    imports = {"steering": {"carsim_name": signals["steering_import"], "mode": "VS_REPLACE", "initial": 0.0, "scale_to_carsim": 0.017453292519943295, "offset_to_carsim": 0.0}}
    outputs = {
        "speed_mps": {"carsim_name": signals["speed"], "scale_from_carsim": 1.0, "offset_from_carsim": 0.0},
        "x_m": {"carsim_name": signals["x"], "scale_from_carsim": 1.0, "offset_from_carsim": 0.0},
        "y_m": {"carsim_name": signals["y"], "scale_from_carsim": 1.0, "offset_from_carsim": 0.0},
        "yaw_rate_rad_s": {"carsim_name": signals["yaw_rate"], "scale_from_carsim": 1.0, "offset_from_carsim": 0.0},
    }
    return CosimConfig(
        str(data["required_python_env"]), "", duration, 0.0, 0.0,
        "controllers.sine_controller", "SineController", MappingProxyType({"amplitude_deg": amplitude, "frequency_hz": frequency}),
        _freeze_specs(imports), _freeze_specs(outputs), solver, source, str(data["baseline_uuid"]),
        MappingProxyType(signals), amplitude, frequency,
    )


def read_config(path):
    config_path = _absolute(path)
    if not os.path.isfile(config_path):
        raise ConfigError("Configuration file does not exist: {}".format(config_path))
    try:
        # 运行参数与归档快照来自同一次读取，避免文件恰好被编辑时记录错配。
        with open(config_path, "rb") as stream:
            source = stream.read()
        data = json.loads(source.decode("utf-8"))
        config = _new_config(data) if "run_source" in data else _legacy_config(data)
        return config, data, source
    except ConfigError:
        raise
    except (KeyError, OSError, TypeError, ValueError) as exc:
        raise ConfigError("Cannot read configuration file {}: {}".format(config_path, exc))


def load_config(path):
    return read_config(path)[0]


def validate_runtime(executable, pointer_bits, required_env):
    environment_name = os.path.basename(os.path.dirname(os.path.abspath(executable)))
    if environment_name.lower() != required_env.lower():
        raise ConfigError("Python must run from {} (got {})".format(required_env, executable))
    if pointer_bits != 64:
        raise ConfigError("Python must be 64-bit (got {}-bit)".format(pointer_bits))
