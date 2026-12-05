import argparse
import ctypes
import json
import logging
import os
import sys
import time
from dataclasses import replace

from carla_bridge import CarlaBridge
from carsim_adapter import VehicleSimAdapter
from controller_loader import load_controller
from cosim_config import load_config, validate_runtime
from multirate import MultiRateSchedule
from prepare_run import prepare_run
from recorder import ResultRecorder
from result_publisher import publish_results
from run_discovery import resolve_runtime_config


LOGGER = logging.getLogger("carla_carsim_python")


def _load_raw(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def run_full_cosim(
    config_path, duration_override=None, bridge_factory=CarlaBridge, publish_to_carsim=False
):
    """运行纯Python CARLA/CarSim多速率联合仿真。"""
    config_path = os.path.abspath(config_path)
    project_root = os.path.dirname(config_path)
    raw = _load_raw(config_path)
    config = load_config(config_path)
    validate_runtime(sys.executable, ctypes.sizeof(ctypes.c_void_p) * 8, config.required_python_env)
    if duration_override is not None:
        if duration_override <= 0:
            raise ValueError("duration must be positive")
        config = replace(config, duration_s=float(duration_override))
    simfile = prepare_run(config, project_root)
    config, _manifest = resolve_runtime_config(
        config, os.path.join(project_root, "runtime", "run_manifest.json")
    )
    # timing中的数值均为“仿真时间”，不是电脑墙钟时间或网络超时。
    timing = raw["timing"]
    carla_config = dict(raw["carla"], step_s=float(timing["carla_step_s"]))
    output_root = os.path.join(project_root, "outputs", "full_python")
    os.makedirs(output_root, exist_ok=True)
    output_csv = os.path.join(output_root, "carsim_states.csv")
    controller = load_controller(config) if "steering" in config.imports else None
    recorder = ResultRecorder(config.imports.keys(), config.outputs.keys())
    road_controls = {
        name: float(spec.get("initial", 0.0))
        for name, spec in config.imports.items() if name != "steering"
    }
    wall_start = time.perf_counter()
    carla_ticks = road_updates = control_updates = solver_steps = 0

    with VehicleSimAdapter(
        config.solver_dll, imports=config.imports, outputs=config.outputs
    ) as adapter:
        current_time = adapter.read_model(simfile)
        adapter.activate_imports()
        adapter.bind_interface()
        adapter.initialize(current_time)
        state = adapter.read_state()
        steering = {}
        if controller is not None:
            controller.reset(dict(state))
            steering = controller.update(current_time, dict(state))
            if set(steering) != {"steering"}:
                raise ValueError("full co-simulation controller must return only steering")
        controls = dict(road_controls, **steering)

        with bridge_factory(carla_config, output_root) as bridge:
            bridge.connect(state)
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
            # 以实测CarSim原生步长建立四条事件时间轴：
            # control=可选Python控制器，road=四轮射线，
            # carla=world.tick/视觉，record=CSV采样。
            schedule = MultiRateSchedule(solver_step, {
                "control": float(timing["control_step_s"]),
                "road": float(timing["road_step_s"]),
                "carla": float(timing["carla_step_s"]),
                "record": float(timing["record_step_s"]),
            })
            schedule.advance(1)
            total_steps = int(round(config.duration_s / solver_step))

            while True:
                current_time = adapter.time.value
                # 先处理当前时刻到期的事件，再批量推进到下一个事件。
                if schedule.due("record"):
                    recorder.append_sample(current_time, controls, state)
                if solver_steps >= total_steps or adapter.should_stop():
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
                schedule.advance(completed)
                solver_steps += completed
                if completed < batch:
                    break

            lane_output = os.path.join(output_root, "lanes.json")
            with open(lane_output, "w", encoding="utf-8") as stream:
                json.dump(bridge.lanes, stream, ensure_ascii=False, indent=2)

    recorder.write(output_csv)
    published = None
    if publish_to_carsim:
        published = publish_results(
            simfile=simfile,
            source_run_all=config.source_run_all,
            baseline_uuid=config.baseline_uuid,
        )
    wall_elapsed = time.perf_counter() - wall_start
    summary = {
        "status": "success",
        "simulation_duration_s": config.duration_s,
        "wall_elapsed_s": wall_elapsed,
        "real_time_factor": config.duration_s / wall_elapsed if wall_elapsed else None,
        "solver_step_s": solver_step,
        "solver_steps": solver_steps,
        "control_updates": control_updates,
        "road_updates": road_updates,
        "carla_ticks": carla_ticks,
        "records": len(recorder.rows),
        "output_csv": output_csv,
        "published_results": published,
    }
    summary_path = os.path.join(output_root, "run_summary.json")
    with open(summary_path, "w", encoding="utf-8", newline="\n") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
    return summary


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
