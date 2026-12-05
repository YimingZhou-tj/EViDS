import argparse
import ctypes
import json
import logging
import os
import sys
from dataclasses import replace

from carsim_adapter import VehicleSimAdapter
from controller import SineSteeringController
from controller_loader import load_controller
from cosim_config import load_config, validate_runtime
from recorder import ResultRecorder
from result_publisher import publish_results
from run_discovery import resolve_runtime_config


LOGGER = logging.getLogger("carsim_python_cosim")


def _span(rows, key):
    values = [row[key] for row in rows]
    return max(values) - min(values) if values else 0.0


def run_simulation(config, simfile, output_csv, adapter_factory=VehicleSimAdapter):
    if hasattr(config, "imports"):
        return _run_generic(config, simfile, output_csv, adapter_factory)
    controller = SineSteeringController(
        config.steering_amplitude_deg, config.steering_frequency_hz
    )
    recorder = ResultRecorder()
    with adapter_factory(config.solver_dll, config.signals) as adapter:
        current_time = adapter.read_model(simfile)
        stop_time = current_time + config.duration_s
        adapter.activate_steering_import()
        adapter.bind_signals()
        adapter.initialize(current_time)
        while current_time < stop_time and not adapter.should_stop():
            steering = controller.command(current_time)
            sample = adapter.step(steering)
            recorder.append(
                sample.time_s,
                steering,
                sample.speed_mps,
                sample.x_m,
                sample.y_m,
                sample.yaw_rate_rad_s,
            )
            current_time = sample.time_s

    if not recorder.rows:
        raise RuntimeError("CarSim produced no integration samples")
    recorder.write(output_csv)
    rows = recorder.rows
    return {
        "status": "success",
        "samples": len(rows),
        "start_time_s": rows[0]["time_s"],
        "end_time_s": rows[-1]["time_s"],
        "output_csv": os.path.abspath(output_csv),
        "steering_span_deg": _span(rows, "steering_deg"),
        "speed_span_mps": _span(rows, "speed_mps"),
        "x_span_m": _span(rows, "x_m"),
        "y_span_m": _span(rows, "y_m"),
    }


def _solver_step(simfile):
    input_path = None
    with open(simfile, "r", encoding="utf-8") as stream:
        for line in stream:
            parts = line.strip().split(None, 1)
            if len(parts) == 2 and parts[0].upper() == "INPUT":
                input_path = parts[1]
                break
    if not input_path:
        raise ValueError("Simfile has no INPUT")
    with open(input_path, "r", encoding="utf-8") as stream:
        for line in stream:
            parts = line.strip().split()
            if len(parts) >= 2 and parts[0].lower() == "tstep":
                return float(parts[1])
    raise ValueError("Run_all.par has no tstep")


def _integer_ratio(period, solver_step, label):
    ratio = int(round(period / solver_step))
    if ratio < 1 or abs(ratio * solver_step - period) > 1e-9:
        raise ValueError("{} must be an integer multiple of CarSim tstep {}".format(label, solver_step))
    return ratio


def _run_generic(config, simfile, output_csv, adapter_factory):
    declared_solver_step = _solver_step(simfile)
    controller = load_controller(config)
    recorder = ResultRecorder(config.imports.keys(), config.outputs.keys())
    with adapter_factory(config.solver_dll, imports=config.imports, outputs=config.outputs) as adapter:
        current_time = adapter.read_model(simfile)
        stop_time = current_time + config.duration_s
        adapter.activate_imports(); adapter.bind_interface(); adapter.initialize(current_time)
        state = adapter.read_state(); controller.reset(dict(state))
        controls = controller.update(current_time, dict(state))
        if set(controls) != set(config.imports):
            raise ValueError("Controller outputs must exactly match configured imports")
        previous_time = current_time
        state = adapter.integrate(controls); current_time = adapter.time.value
        solver_step = current_time - previous_time
        if solver_step <= 0:
            raise RuntimeError("CarSim did not advance time during integration")
        control_step = config.control_step_s or solver_step
        record_step = config.record_step_s or solver_step
        control_ratio = _integer_ratio(control_step, solver_step, "control_step_s")
        record_ratio = _integer_ratio(record_step, solver_step, "record_step_s")
        step_index = 1
        if step_index % record_ratio == 0:
            recorder.append_sample(current_time, controls, state)
        while current_time < stop_time and not adapter.should_stop():
            if step_index % control_ratio == 0:
                controls = controller.update(current_time, dict(state))
                if set(controls) != set(config.imports):
                    raise ValueError("Controller outputs must exactly match configured imports")
            state = adapter.integrate(controls); current_time = adapter.time.value; step_index += 1
            if step_index % record_ratio == 0:
                recorder.append_sample(current_time, controls, state)
    if not recorder.rows: raise RuntimeError("CarSim produced no recorded samples")
    recorder.write(output_csv)
    summary = {"status": "success", "samples": len(recorder.rows), "start_time_s": recorder.rows[0]["time_s"], "end_time_s": recorder.rows[-1]["time_s"], "output_csv": os.path.abspath(output_csv), "declared_solver_step_s": declared_solver_step, "solver_step_s": solver_step, "control_step_s": control_step, "record_step_s": record_step}
    for key in recorder.fieldnames[1:]: summary[key + "_span"] = _span(recorder.rows, key)
    return summary


def _build_parser():
    parser = argparse.ArgumentParser(description="Run CarSim/Python step co-simulation")
    parser.add_argument("--config", default="config.json")
    parser.add_argument("--simfile", default=os.path.join("runtime", "baseline.sim"))
    parser.add_argument(
        "--output", default=os.path.join("outputs", "carsim_python_cosim.csv")
    )
    parser.add_argument("--duration", type=float)
    parser.add_argument(
        "--publish-results", action="store_true", help="copy results back to CarSim LastRun"
    )
    return parser


def main(argv=None):
    args = _build_parser().parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        config = load_config(args.config)
        project_root = os.path.dirname(os.path.abspath(args.config))
        if getattr(config, "carsim_simfile", ""):
            config, _manifest = resolve_runtime_config(
                config, os.path.join(project_root, "runtime", "run_manifest.json")
            )
        pointer_bits = ctypes.sizeof(ctypes.c_void_p) * 8
        validate_runtime(sys.executable, pointer_bits, config.required_python_env)
        if args.duration is not None:
            if args.duration <= 0:
                raise ValueError("--duration must be positive")
            config = replace(config, duration_s=args.duration)
        simfile = os.path.abspath(args.simfile)
        LOGGER.info("Python: %s (%d-bit)", sys.executable, pointer_bits)
        LOGGER.info("CarSim solver: %s", config.solver_dll)
        LOGGER.info("Simfile: %s", simfile)
        summary = run_simulation(config, simfile, args.output)
        summary["published_results"] = None
        if args.publish_results:
            summary["published_results"] = publish_results(
                simfile=simfile,
                source_run_all=config.source_run_all,
                baseline_uuid=config.baseline_uuid,
            )
        summary["python_executable"] = sys.executable
        summary["solver_dll"] = config.solver_dll
        print(json.dumps(summary, ensure_ascii=False, sort_keys=True))
        return 0
    except Exception as exc:
        LOGGER.exception("Co-simulation failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
