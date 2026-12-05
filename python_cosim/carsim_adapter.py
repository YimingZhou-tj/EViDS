import ctypes
import math
import os
from dataclasses import dataclass


class AdapterError(RuntimeError):
    pass


@dataclass(frozen=True)
class CarSimSample:
    time_s: float
    speed_mps: float
    x_m: float
    y_m: float
    yaw_rate_rad_s: float


def _legacy_specs(signals):
    return (
        {"steering": {"carsim_name": signals["steering_import"], "mode": "VS_REPLACE", "initial": 0.0, "scale_to_carsim": math.pi / 180.0, "offset_to_carsim": 0.0}},
        {
            "speed_mps": {"carsim_name": signals["speed"]}, "x_m": {"carsim_name": signals["x"]},
            "y_m": {"carsim_name": signals["y"]}, "yaw_rate_rad_s": {"carsim_name": signals["yaw_rate"]},
        },
    )


class VehicleSimAdapter:
    """CarSim 2019 VehicleSim DLL的Python封装。"""
    def __init__(self, solver_dll, signals=None, imports=None, outputs=None, dll_loader=ctypes.CDLL):
        self.solver_dll = os.path.abspath(solver_dll)
        self.legacy_signals = dict(signals or {})
        if imports is None or outputs is None:
            imports, outputs = _legacy_specs(self.legacy_signals)
        self.imports = {key: dict(value) for key, value in imports.items()}
        self.outputs = {key: dict(value) for key, value in outputs.items()}
        self.dll_loader, self.dll = dll_loader, None
        self.time = ctypes.c_double(0.0)
        self.pointers, self.input_pointers, self.output_pointers = {}, {}, {}
        self.model_read = self.initialized = self.terminated = False
        self.termination_error = None
        self.last_step_requested_stop = False
        # VehicleSim keeps these callbacks beyond the ctypes call boundary.
        # Holding references on the adapter prevents them from being garbage-collected.
        self._external_setdef_callback = None
        self._external_scan_callback = None

    def __enter__(self): self.load(); return self
    def __exit__(self, exc_type, exc_value, traceback):
        try: self.terminate()
        except AdapterError as error:
            self.termination_error = error
            if exc_type is None: raise
        return False

    def load(self):
        if self.dll is not None: raise AdapterError("CarSim solver is already loaded")
        try: self.dll = self.dll_loader(self.solver_dll); self._bind_api()
        except (OSError, AttributeError) as exc:
            self.dll = None
            raise AdapterError("Cannot load VehicleSim API from {}: {}".format(self.solver_dll, exc))

    def _bind_api(self):
        dp = ctypes.POINTER(ctypes.c_double)
        self._setdef_callback_type = ctypes.CFUNCTYPE(None)
        self._scan_callback_type = ctypes.CFUNCTYPE(
            ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p
        )
        signatures = {"vs_setdef_and_read": ([ctypes.c_char_p, self._setdef_callback_type, self._scan_callback_type], ctypes.c_double), "vs_statement": ([ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int], ctypes.c_int), "vs_get_var_ptr": ([ctypes.c_char_p], dp), "vs_initialize": ([ctypes.c_double, ctypes.c_void_p, ctypes.c_void_p], None), "vs_integrate": ([dp, ctypes.c_void_p], ctypes.c_int), "vs_stop_run": ([], ctypes.c_int), "vs_error_occurred": ([], ctypes.c_int), "vs_terminate_run": ([ctypes.c_double], None), "vs_free_all": ([], None)}
        for name, (args, result) in signatures.items():
            fn = getattr(self.dll, name); fn.argtypes = args; fn.restype = result
        if hasattr(self.dll, "vs_get_error_message"):
            self.dll.vs_get_error_message.argtypes = []
            self.dll.vs_get_error_message.restype = ctypes.c_char_p

    def read_model(self, simfile):
        self._require_loaded(); path = os.path.abspath(simfile)
        if not os.path.isfile(path): raise AdapterError("Simfile does not exist: {}".format(path))
        # CarSim 2019旧工况会保存这两个外部模型回调，不能直接传空指针。
        self._external_setdef_callback = self._setdef_callback_type(lambda: None)
        self._external_scan_callback = self._scan_callback_type(
            lambda _keyword, _buffer: 0
        )
        self.time.value = float(
            self.dll.vs_setdef_and_read(
                os.fsencode(path),
                self._external_setdef_callback,
                self._external_scan_callback,
            )
        )
        error_code = int(self.dll.vs_error_occurred())
        if error_code:
            message = self._solver_error_message()
            self.dll.vs_free_all()
            raise AdapterError("VehicleSim error while reading the CarSim model (code {}): {}".format(error_code, message))
        self.model_read = True; return self.time.value

    def activate_imports(self):
        """将配置变量声明为Python可写的CarSim输入。"""
        self._require_model_read()
        for logical, spec in self.imports.items():
            if not bool(spec.get("activate", True)):
                continue
            initial = spec.get("initial", 0.0)
            initial_text = "{:g}".format(float(initial))
            command = "{} {} {}".format(spec["carsim_name"], spec.get("mode", "VS_REPLACE"), initial_text)
            result = self.dll.vs_statement(b"IMPORT", command.encode("ascii"), 1)
            if result: raise AdapterError("CarSim rejected IMPORT {} ({})".format(logical, result))
            self._raise_if_solver_error("activating {}".format(spec["carsim_name"]))

    def activate_steering_import(self): self.activate_imports()

    def bind_interface(self):
        """取得输入/输出的DLL内存指针，后续不再通过文件交换数据。"""
        self._require_model_read()
        def bind(specs):
            found = {}
            for logical, spec in specs.items():
                pointer = self.dll.vs_get_var_ptr(str(spec["carsim_name"]).upper().encode("ascii"))
                if not pointer: raise AdapterError("CarSim variable is unavailable: {} ({})".format(spec["carsim_name"], logical))
                found[logical] = pointer
            return found
        self.input_pointers, self.output_pointers = bind(self.imports), bind(self.outputs)
        if self.legacy_signals:
            self.pointers = {"steering_import": self.input_pointers["steering"], "speed": self.output_pointers["speed_mps"], "x": self.output_pointers["x_m"], "y": self.output_pointers["y_m"], "yaw_rate": self.output_pointers["yaw_rate_rad_s"]}
        else: self.pointers = dict(self.input_pointers, **self.output_pointers)

    def bind_signals(self): self.bind_interface()

    def initialize(self, start_time=None):
        self._require_model_read()
        if not self.input_pointers or not self.output_pointers: raise AdapterError("CarSim interface must be bound before initialization")
        if start_time is not None: self.time.value = float(start_time)
        self.dll.vs_initialize(self.time.value, None, None); self._raise_if_solver_error("initializing CarSim"); self.initialized = True

    def read_state(self):
        state = {}
        for logical, spec in self.outputs.items():
            raw = self.output_pointers[logical].contents.value
            value = raw * float(spec.get("scale_from_carsim", 1.0)) + float(spec.get("offset_from_carsim", 0.0))
            if not math.isfinite(value): raise AdapterError("CarSim returned non-finite {}".format(logical))
            state[logical] = value
        return state

    def integrate(self, controls):
        if not self.initialized: raise AdapterError("CarSim is not initialized")
        if set(controls) != set(self.imports): raise AdapterError("Control keys must exactly match configured imports")
        for logical, spec in self.imports.items():
            value = float(controls[logical])
            if not math.isfinite(value): raise AdapterError("control {} must be finite".format(logical))
            self.input_pointers[logical].contents.value = value * float(spec.get("scale_to_carsim", 1.0)) + float(spec.get("offset_to_carsim", 0.0))
        self.last_step_requested_stop = bool(self.dll.vs_integrate(ctypes.byref(self.time), None))
        self._raise_if_solver_error("CarSim integration")
        return self.read_state()

    def integrate_steps(self, controls, step_count):
        """写入一次输入后连续推进多个CarSim原生步。

        CARLA、路面和控制事件在批次外处理。内部积分留在VehicleSim DLL中，
        用于消除原Simulink/Python方案每1 ms一次的跨语言往返。
        """
        if not self.initialized:
            raise AdapterError("CarSim is not initialized")
        if set(controls) != set(self.imports):
            raise AdapterError("Control keys must exactly match configured imports")
        count = int(step_count)
        if count <= 0:
            raise AdapterError("step_count must be positive")
        for logical, spec in self.imports.items():
            value = float(controls[logical])
            if not math.isfinite(value):
                raise AdapterError("control {} must be finite".format(logical))
            self.input_pointers[logical].contents.value = (
                value * float(spec.get("scale_to_carsim", 1.0))
                + float(spec.get("offset_to_carsim", 0.0))
            )
        completed = 0
        for _index in range(count):
            self.last_step_requested_stop = bool(
                self.dll.vs_integrate(ctypes.byref(self.time), None)
            )
            completed += 1
            if self.last_step_requested_stop:
                break
        self._raise_if_solver_error("CarSim batched integration")
        return self.read_state(), completed

    def step(self, steering_deg):
        state = self.integrate({"steering": steering_deg})
        return CarSimSample(self.time.value, state["speed_mps"], state["x_m"], state["y_m"], state["yaw_rate_rad_s"])

    def should_stop(self): self._require_loaded(); return self.last_step_requested_stop or bool(self.dll.vs_stop_run())
    def terminate(self):
        if self.terminated: return
        code = 0
        if self.dll is not None:
            if self.initialized: self.dll.vs_terminate_run(self.time.value); code = int(self.dll.vs_error_occurred())
            elif self.model_read: self.dll.vs_free_all()
        self.terminated = True; self.initialized = self.model_read = False
        if code: raise AdapterError("VehicleSim error while terminating CarSim (code {})".format(code))
    def _raise_if_solver_error(self, phase):
        code = int(self.dll.vs_error_occurred())
        if code:
            raise AdapterError("VehicleSim error while {} (code {}): {}".format(phase, code, self._solver_error_message()))
    def _solver_error_message(self):
        getter = getattr(self.dll, "vs_get_error_message", None)
        if getter is None:
            return "no solver message available"
        raw = getter()
        if not raw:
            return "no solver message available"
        return raw.decode("mbcs", errors="replace")
    def _require_loaded(self):
        if self.dll is None: raise AdapterError("CarSim solver is not loaded")
    def _require_model_read(self):
        self._require_loaded()
        if not self.model_read: raise AdapterError("CarSim model has not been read")
