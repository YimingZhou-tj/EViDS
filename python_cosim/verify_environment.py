import argparse
import ctypes
import json
import platform
import sys

from cosim_config import load_config, validate_runtime
from run_discovery import discover_run


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check the CARLA 0.9.11 / CarSim 2019 setup")
    parser.add_argument("--config", default="full_cosim_config.json")
    parser.add_argument(
        "--check-server", action="store_true", help="connect to the configured CARLA server"
    )
    args = parser.parse_args(argv)
    try:
        if sys.platform != "win32" or sys.version_info[:2] != (3, 7):
            raise ValueError("Use Windows with 64-bit Python 3.7 for this release")
        config = load_config(args.config)
        pointer_bits = ctypes.sizeof(ctypes.c_void_p) * 8
        validate_runtime(sys.executable, pointer_bits, config.required_python_env)
        discovered = discover_run(config.carsim_simfile, config.solver_dll)

        import carla

        with open(args.config, encoding="utf-8") as stream:
            carla_config = json.load(stream)["carla"]
        client = carla.Client(str(carla_config["host"]), int(carla_config["port"]))
        client_version = client.get_client_version()
        if client_version != "0.9.11" or not hasattr(carla.World, "cast_ray"):
            raise ValueError(
                "Expected the CARLA 0.9.11 Python API with World.cast_ray (got {})".format(client_version)
            )

        summary = {
            "status": "ok",
            "python": sys.executable,
            "python_version": platform.python_version(),
            "python_bits": pointer_bits,
            "carla_module": carla.__file__,
            "carla_client_version": client_version,
            "carsim_simfile": discovered["source_simfile"],
            "carsim_run_all": discovered["source_run_all"],
            "carsim_solver": discovered["solver_dll"],
        }
        if args.check_server:
            client.set_timeout(float(carla_config.get("timeout_s", 20.0)))
            server_version = client.get_server_version()
            if server_version != client_version:
                raise ValueError(
                    "CARLA server version {} differs from client {}".format(server_version, client_version)
                )
            summary["carla_server_version"] = server_version
            summary["carla_current_map"] = client.get_world().get_map().name
    except (ImportError, OSError, RuntimeError, ValueError, KeyError) as error:
        parser.exit(1, "Environment check failed: {}\n".format(error))

    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
