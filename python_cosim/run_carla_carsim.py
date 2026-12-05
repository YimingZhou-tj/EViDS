import argparse
import ctypes
import json
import logging
import math
import os
import sys
import time
from dataclasses import replace

from carla_bridge import CarlaBridge
from carsim_adapter import VehicleSimAdapter
from controller_loader import load_controller
from cosim_config import read_config, validate_runtime
from multirate import MultiRateSchedule
from prepare_run import prepare_archived_run
from recorder import ResultRecorder
from result_publisher import publish_results
from run_archive import duration_summary, finish_archive


LOGGER = logging.getLogger("carla_carsim_python")


def run_full_cosim(
    config_path, duration_override=None, bridge_factory=CarlaBridge, publish_to_carsim=False
):
    """运行纯Python CARLA/CarSim多速率联合仿真。"""
    wall_start = time.perf_counter()
    config_path = os.path.abspath(config_path)
    config, raw, snapshot = read_config(config_path)
    validate_runtime(sys.executable, ctypes.sizeof(ctypes.c_void_p) * 8, config.required_python_env)
    if duration_override is not None:
        if not math.isfinite(duration_override) or duration_override <= 0:
            raise ValueError("duration must be finite and positive")
        config = replace(config, duration_s=float(duration_override))
    root, simfile, config, manifest = prepare_archived_run(
        config, config_path, raw, snapshot, route="carla_carsim",
        duration_override=duration_override, publish=publish_to_carsim,
    )
    output_root = root / "outputs" / "full_python"
    output_root.mkdir()
    summary_path = output_root / "run_summary.json"
    timing = raw["timing"]
    carla_config = dict(raw["carla"], step_s=float(timing["carla_step_s"]))
    manifest["paths"].update(
        state_csv="outputs/full_python/carsim_states.csv",
        carla_frames="outputs/full_python/carla_frames.csv",
        lanes="outputs/full_python/lanes.json",
        sensor_directory="outputs/full_python/sensors",
    )
    summary = {
        "run_id": root.name, "run_directory": str(root),
        "requested_duration_s": config.duration_s, "published_results": None,
    }
    try:
        result = _run_solver(config, simfile, timing, carla_config, output_root, bridge_factory, manifest)
        start, end, reason = result.pop("solver_timeline")
        summary.update(result)
        summary.update(duration_summary(config.duration_s, start, end, reason, time.perf_counter() - wall_start))
        if publish_to_carsim:
            summary["published_results"] = publish_results(
                simfile=simfile,
                source_run_all=config.source_run_all,
                baseline_uuid=config.baseline_uuid,
            )
        # 兼容旧调用者，simulation_duration_s 仍表示请求值。
        summary["simulation_duration_s"] = config.duration_s
        summary["status"] = "success"
    except Exception as exc:
        summary["status"] = "failed"
        summary.setdefault("stop_reason", "error")
        summary["error"] = str(exc)
        finish_archive(root, manifest, summary, summary_path)
        raise
    finish_archive(root, manifest, summary, summary_path)
    return summary


def _run_solver(config, simfile, timing, carla_config, output_root, bridge_factory, manifest):
    output_csv = os.path.join(output_root, "carsim_states.csv")
    controller = load_controller(config) if "steering" in config.imports else None
    recorder = ResultRecorder(config.imports.keys(), config.outputs.keys())
    road_controls = {
        name: float(spec.get("initial", 0.0))
        for name, spec in config.imports.items() if name != "steering"
    }
    carla_ticks = road_updates = control_updates = solver_steps = 0

    with VehicleSimAdapter(
        config.solver_dll, imports=config.imports, outputs=config.outputs
    ) as adapter:
        current_time = adapter.read_model(simfile)
        adapter.activate_imports()
        adapter.bind_interface()
        adapter.initialize(current_time)
        solver_start = adapter.time.value
        state = adapter.read_state()
        manifest["initial_carsim_pose"] = {
            name: state[name] for name in ("x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "yaw_deg")
            if name in state
        }
        steering = {}
        if controller is not None:
            controller.reset(dict(state))
            steering = controller.update(current_time, dict(state))
            if set(steering) != {"steering"}:
                raise ValueError("full co-simulation controller must return only steering")
        controls = dict(road_controls, **steering)

        with bridge_factory(carla_config, output_root) as bridge:
            bridge.connect(state)
            manifest["tools"].update(getattr(bridge, "versions", {}))
            manifest["scenario_generation"] = getattr(bridge, "scenario_generation", None)
            road_controls = bridge.sample_surface(state)
            road_updates += 1
            controls.update(road_controls)
            bridge.sync(current_time, state, road_controls)
            carla_ticks += 1

            before = adapter.time.value
            state, completed = adapter.integrate_steps(controls, 1)
            solver_step = adapter.time.value - before
            if completed != 1 or solver_step <= 0:
                raise RuntimeError("CarSim did not complete the probe integration step")
            solver_steps = 1
            # 以实测CarSim原生步长建立四条事件时间轴，周期单位为仿真秒。
            # control=可选Python控制器，road=四轮射线，
            # carla=world.tick/视觉，record=CSV采样。
            periods = {
                "control": float(timing["control_step_s"]),
                "road": float(timing["road_step_s"]),
                "carla": float(timing["carla_step_s"]),
                "record": float(timing["record_step_s"]),
            }
            schedule = MultiRateSchedule(solver_step, periods)
            manifest["resolved_timing"] = {
                "solver_step_s": solver_step, "periods_s": periods, "steps_per_event": schedule.ratios,
            }
            schedule.advance(1)
            total_steps = int(round(config.duration_s / solver_step))

            while True:
                current_time = adapter.time.value
                # 先处理当前时刻到期的事件，再批量推进到下一个事件。
                if schedule.due("record"):
                    recorder.append_sample(current_time, controls, state)
                if solver_steps >= total_steps:
                    stop_reason = "step_budget"
                    break
                if adapter.should_stop():
                    stop_reason = "solver_stop_condition"
                    break
                if controller is not None and schedule.due("control"):
                    steering = controller.update(current_time, dict(state))
                    if set(steering) != {"steering"}:
                        raise ValueError("full co-simulation controller must return only steering")
                    controls.update(steering)
                    control_updates += 1
                if schedule.due("road"):
                    # 生成四轮ZGND/MUX/MUY；中间1 ms积分步保持这一组路面值。
                    road_controls = bridge.sample_surface(state)
                    controls.update(road_controls)
                    road_updates += 1
                if schedule.due("carla"):
                    # 渲染和车辆视觉位姿无需跟随1 ms动力学步逐步tick。
                    bridge.sync(current_time, state, road_controls)
                    carla_ticks += 1
                batch = schedule.next_batch_size(total_steps - solver_steps)
                # VehicleSim DLL内部连续积分，避免每1 ms跨语言处理全部逻辑。
                state, completed = adapter.integrate_steps(controls, batch)
                if completed:
                    schedule.advance(completed)
                solver_steps += completed
                if completed < batch:
                    stop_reason = "partial_integration"
                    break

            solver_end = adapter.time.value
            lane_output = os.path.join(output_root, "lanes.json")
            with open(lane_output, "w", encoding="utf-8") as stream:
                json.dump(bridge.lanes, stream, ensure_ascii=False, indent=2)

    recorder.write(output_csv)
    return {
        "solver_timeline": (solver_start, solver_end, stop_reason),
        "solver_step_s": solver_step,
        "solver_steps": solver_steps,
        "control_updates": control_updates,
        "road_updates": road_updates,
        "carla_ticks": carla_ticks,
        "records": len(recorder.rows),
        "output_csv": output_csv,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="Pure Python CARLA 0.9.11 / CarSim 2019 co-simulation")
    parser.add_argument("--config", default="full_cosim_config.json")
    parser.add_argument("--duration", type=float)
    parser.add_argument(
        "--publish-results", action="store_true", help="copy results back to CarSim LastRun"
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        summary = run_full_cosim(args.config, args.duration, publish_to_carsim=args.publish_results)
        print(json.dumps(summary, ensure_ascii=False, sort_keys=True))
        return 0
    except Exception as exc:
        LOGGER.exception("Full CARLA/CarSim co-simulation failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
