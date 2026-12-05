import csv
import math
import os
import random
import threading
from concurrent.futures import ThreadPoolExecutor

from coordinate_mapping import CarSimToCarlaMapper


WHEEL_ORDER = ("l1", "r1", "l2", "r2")


class LatestFrame:
    """线程安全地保存某个CARLA传感器最近一次回调数据。"""
    def __init__(self):
        self._lock = threading.Lock()
        self.frame = None

    def __call__(self, frame):
        with self._lock:
            self.frame = frame

    def get(self):
        with self._lock:
            return self.frame


class CarlaBridge:
    """同步CARLA车辆和传感器，并向CarSim提供四轮路面反馈。"""

    def __init__(self, config, output_root, carla_module=None):
        self.config = dict(config)
        self.output_root = os.path.abspath(output_root)
        self.carla = carla_module
        self.mapper = CarSimToCarlaMapper(self.config.get("mirror_sign", -1.0))
        self.client = self.world = self.map = self.vehicle = self.spectator = None
        self.actors = []
        self.prop_actors = []
        self.prop_obbs = []
        self.sensors = {}
        self.original_settings = None
        self.initial_ground = [None] * 4
        self.cached_tire_z = [0.0] * 4
        self.filtered_z = [0.0] * 4
        self.last_target_detect = [0.0] * 4
        self.lane_refresh_count = 0
        self.lanes = {"center": [], "left": [], "right": []}
        self.csv_stream = self.csv_writer = None
        self.last_pose = None
        self.raycast_executor = None
        surface = self.config.get("surface", {})
        seed = surface.get("mound_seed")
        # 只有显式指定种子才使用独立随机源，保留旧配置的随机序列。
        self.mound_rng = random.Random(seed) if seed is not None else random
        self.scenario_generation = {"map": None, "mound_seed": seed, "spawned_props": []}
        self.versions = {"carla_client_version": None, "carla_server_version": None}

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return False

    def connect(self, initial_state):
        """连接CARLA并建立同步世界、ghost vehicle、工况和传感器。"""
        if self.carla is None:
            import carla
            self.carla = carla
        self.client = self.carla.Client(
            str(self.config.get("host", "127.0.0.1")), int(self.config.get("port", 2000))
        )
        self.client.set_timeout(float(self.config.get("timeout_s", 20.0)))
        current_world = self.client.get_world()
        requested_map = str(self.config.get("map", "Town04"))
        if requested_map and requested_map not in str(current_world.get_map().name):
            current_world = self.client.load_world(requested_map)
        self.world = current_world
        self.map = self.world.get_map()
        self.scenario_generation["map"] = str(self.map.name)
        for side in ("client", "server"):
            get_version = getattr(self.client, "get_{}_version".format(side), None)
            if get_version:
                try:
                    self.versions["carla_{}_version".format(side)] = get_version()
                except (OSError, RuntimeError):
                    # 版本查询仅用于归档，未知时仍使用实际已连接的 CARLA 世界。
                    pass
        self.spectator = self.world.get_spectator()
        raycast_workers = int(
            self.config.get("surface", {}).get("raycast_workers", 1)
        )
        if raycast_workers > 1:
            # 同一仿真时刻的四轮射线可以并发查询。
            self.raycast_executor = ThreadPoolExecutor(
                max_workers=min(raycast_workers, len(WHEEL_ORDER)),
                thread_name_prefix="carla-ray",
            )
        settings = self.world.get_settings()
        self.original_settings = {
            "synchronous_mode": bool(settings.synchronous_mode),
            "fixed_delta_seconds": settings.fixed_delta_seconds,
            "no_rendering_mode": bool(settings.no_rendering_mode),
        }
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = float(self.config.get("step_s", 0.05))
        settings.no_rendering_mode = bool(self.config.get("no_rendering_mode", False))
        self.world.apply_settings(settings)

        pose = self._mapped_pose(initial_state)
        blueprint = self.world.get_blueprint_library().find(
            str(self.config.get("vehicle_blueprint", "vehicle.tesla.model3"))
        )
        transform = self._transform(pose)
        self.vehicle = self.world.try_spawn_actor(blueprint, transform)
        if self.vehicle is None:
            spawn_points = self.map.get_spawn_points()
            if not spawn_points:
                raise RuntimeError("CARLA map has no vehicle spawn points")
            self.vehicle = self.world.spawn_actor(blueprint, spawn_points[0])
            self.vehicle.set_transform(transform)
        self.vehicle.set_simulate_physics(False)
        self.actors.append(self.vehicle)
        self._configure_scene()
        self._spawn_sensors()
        self._open_telemetry()
        self.world.tick()
        return self

    def _mapped_pose(self, state):
        pose = (
            state["x_m"], state["y_m"], state["z_m"],
            state["pitch_deg"], state["roll_deg"], state["yaw_deg"],
        )
        return self.mapper.map_pose(pose)

    def _transform(self, pose):
        return self.carla.Transform(
            self.carla.Location(x=pose[0], y=pose[1], z=pose[2]),
            self.carla.Rotation(pitch=pose[3], roll=pose[4], yaw=pose[5]),
        )

    def _configure_scene(self):
        """按互斥模式配置普通道路、低附着道具或土堆。"""
        surface = self.config.get("surface", {})
        mode = str(surface.get("mode", "baseline_no_props"))
        if mode not in ("baseline_no_props", "low_mu_props", "mound"):
            raise ValueError("unsupported surface mode: {}".format(mode))
        self._clear_existing_surface_props(surface)
        if mode == "low_mu_props" and bool(surface.get("spawn_props", True)):
            self._spawn_low_mu_props(surface)
        elif mode == "mound":
            self._spawn_mounds(surface)

    def _clear_existing_surface_props(self, surface):
        """Match the latest V22 setup cleanup before spawning one exclusive mode."""
        actor_ids = []
        if bool(surface.get("clear_existing_mounds", True)):
            mound_type = str(surface.get("mound_blueprint", "static.prop.dirtdebris01"))
            for actor in self.world.get_actors().filter(mound_type):
                if getattr(actor, "is_alive", False):
                    actor_ids.append(actor.id)
        if bool(surface.get("clear_existing_target_props", True)):
            target_type = str(surface.get("prop_blueprint", "static.prop.dirtdebris01"))
            lane_x = float(surface.get("target_lane_x", 5.4))
            half_width = float(surface.get("lane_width", 3.5)) / 2.0
            start_y = float(surface.get("start_y", -15.0))
            end_y = float(surface.get("end_y", -100.0))
            margin = 2.0 * float(surface.get("tile_size", 1.0))
            x_min, x_max = lane_x - half_width - margin, lane_x + half_width + margin
            y_min, y_max = min(start_y, end_y) - margin, max(start_y, end_y) + margin
            for actor in self.world.get_actors().filter(target_type):
                if not getattr(actor, "is_alive", False) or actor.id in actor_ids:
                    continue
                location = actor.get_location()
                if x_min <= float(location.x) <= x_max and y_min <= float(location.y) <= y_max:
                    actor_ids.append(actor.id)
        if actor_ids:
            self.client.apply_batch_sync(
                [self.carla.command.DestroyActor(actor_id) for actor_id in actor_ids], False
            )

    def _spawn_low_mu_props(self, surface):
        bp = self.world.get_blueprint_library().find(
            str(surface.get("prop_blueprint", "static.prop.dirtdebris01"))
        )
        lane_x = float(surface.get("target_lane_x", 5.4))
        lane_width = float(surface.get("lane_width", 3.5))
        start_y = float(surface.get("start_y", -15.0))
        end_y = float(surface.get("end_y", -100.0))
        tile = float(surface.get("tile_size", 1.0))
        z_offset = float(surface.get("z_offset", 0.02))
        rows = max(0, int(abs(start_y - end_y) // tile))
        columns = max(0, int(lane_width // tile))
        transforms = []
        for row in range(rows):
            y_value = start_y + math.copysign(row * tile, end_y - start_y)
            for column in range(columns):
                x_value = lane_x - lane_width / 2.0 + column * tile
                waypoint = self.map.get_waypoint(self.carla.Location(x=x_value, y=y_value, z=1.0))
                z_value = float(waypoint.transform.location.z) + z_offset
                yaw = float(waypoint.transform.rotation.yaw)
                transforms.append(self.carla.Transform(
                    self.carla.Location(x=x_value, y=y_value, z=z_value),
                    self.carla.Rotation(yaw=yaw),
                ))
        self._batch_spawn(bp, transforms, cache_obb=True)

    def _spawn_mounds(self, surface):
        bp = self.world.get_blueprint_library().find(
            str(surface.get("mound_blueprint", "static.prop.dirtdebris01"))
        )
        transforms = []
        for x_value, y_value in surface.get("mound_positions", [[9.5, 40.0]]):
            yaw = self.mound_rng.uniform(0.0, 360.0) if bool(
                surface.get("mound_random_yaw", True)
            ) else float(surface.get("mound_yaw", 0.0))
            transforms.append(self.carla.Transform(
                self.carla.Location(
                    x=float(x_value), y=float(y_value),
                    z=float(surface.get("mound_spawn_z", 0.05)),
                ),
                self.carla.Rotation(yaw=yaw),
            ))
        self._batch_spawn(bp, transforms, cache_obb=False)

    def _batch_spawn(self, blueprint, transforms, cache_obb):
        commands = [self.carla.command.SpawnActor(blueprint, transform) for transform in transforms]
        responses = self.client.apply_batch_sync(commands, False)
        for response, transform in zip(responses, transforms):
            if response.error:
                continue
            actor = self.world.get_actor(response.actor_id)
            if actor is None:
                continue
            try:
                actor.set_simulate_physics(False)
            except Exception:
                pass
            self.actors.append(actor)
            self.prop_actors.append(actor)
            # 保存成功生成的道具参数，不额外查询或更新 CARLA 世界。
            self.scenario_generation["spawned_props"].append({
                "actor_id": actor.id,
                "blueprint": blueprint.id,
                "location_m": [float(getattr(transform.location, axis)) for axis in ("x", "y", "z")],
                "rotation_deg": [
                    float(getattr(transform.rotation, axis)) for axis in ("pitch", "roll", "yaw")
                ],
            })
            if cache_obb:
                self.prop_obbs.append(self._actor_obb(actor))

    @staticmethod
    def _actor_obb(actor):
        transform = actor.get_transform()
        box = actor.bounding_box
        actor_yaw = float(transform.rotation.yaw)
        radians = math.radians(actor_yaw)
        center_x = float(transform.location.x) + math.cos(radians) * float(box.location.x) - math.sin(radians) * float(box.location.y)
        center_y = float(transform.location.y) + math.sin(radians) * float(box.location.x) + math.cos(radians) * float(box.location.y)
        try:
            box_yaw = float(box.rotation.yaw)
        except Exception:
            box_yaw = 0.0
        return (center_x, center_y, actor_yaw + box_yaw, float(box.extent.x), float(box.extent.y))

    @staticmethod
    def point_in_obb(x_value, y_value, obb, tolerance=0.0):
        center_x, center_y, yaw, extent_x, extent_y = obb
        radians = math.radians(yaw)
        dx, dy = float(x_value) - center_x, float(y_value) - center_y
        local_x = math.cos(radians) * dx + math.sin(radians) * dy
        local_y = -math.sin(radians) * dx + math.cos(radians) * dy
        outside_x = max(abs(local_x) - extent_x, 0.0)
        outside_y = max(abs(local_y) - extent_y, 0.0)
        return math.hypot(outside_x, outside_y) <= float(tolerance)

    def _spawn_sensors(self):
        sensor_config = self.config.get("sensors", {})
        library = self.world.get_blueprint_library()
        common_transform = self.carla.Transform(
            self.carla.Location(x=0.0, y=-0.4, z=1.2), self.carla.Rotation()
        )
        definitions = []
        if sensor_config.get("semantic", True):
            definitions.append(("semantic", "sensor.camera.semantic_segmentation", common_transform))
        if sensor_config.get("depth", True):
            definitions.append(("depth", "sensor.camera.depth", common_transform))
        camera_x = float(sensor_config.get("camera_x", 1.5))
        camera_y = float(sensor_config.get("camera_y_offset", 0.5))
        camera_z = float(sensor_config.get("camera_height", 1.2))
        if sensor_config.get("stereo_rgb", True):
            definitions.extend([
                ("left_rgb", "sensor.camera.rgb", self.carla.Transform(self.carla.Location(x=camera_x, y=-camera_y, z=camera_z))),
                ("right_rgb", "sensor.camera.rgb", self.carla.Transform(self.carla.Location(x=camera_x, y=camera_y, z=camera_z))),
            ])
        if sensor_config.get("lidar", False):
            definitions.append(("lidar", "sensor.lidar.ray_cast", self.carla.Transform(self.carla.Location(x=-0.5, y=0.0, z=1.8))))
        for name, blueprint_name, transform in definitions:
            blueprint = library.find(blueprint_name)
            if "camera" in blueprint_name:
                blueprint.set_attribute("image_size_x", str(int(sensor_config.get("width", 752))))
                blueprint.set_attribute("image_size_y", str(int(sensor_config.get("height", 480))))
                blueprint.set_attribute("fov", str(float(sensor_config.get("fov", 90.0))))
                blueprint.set_attribute("sensor_tick", str(float(self.config.get("step_s", 0.05))))
            else:
                for key, default in (("range", 100.0), ("channels", 64), ("points_per_second", 500000), ("upper_fov", 15.0), ("lower_fov", -25.0)):
                    blueprint.set_attribute(key, str(sensor_config.get("lidar_" + key, default)))
                blueprint.set_attribute("rotation_frequency", str(1.0 / float(self.config.get("step_s", 0.05))))
                blueprint.set_attribute("sensor_tick", str(float(self.config.get("step_s", 0.05))))
            actor = self.world.spawn_actor(blueprint, transform, attach_to=self.vehicle)
            receiver = LatestFrame()
            actor.listen(receiver)
            self.actors.append(actor)
            self.sensors[name] = receiver

    def sync(self, time_s, state, surface_values):
        """执行一次低频CARLA世界/视觉更新，当前周期为50 ms。"""
        pose = self._mapped_pose(state)
        self.vehicle.set_transform(self._transform(pose))
        self._set_spectator(pose)
        frame = self.world.tick()
        actual = self.vehicle.get_transform()
        self.last_pose = (
            float(actual.location.x), float(actual.location.y), float(actual.location.z),
            float(actual.rotation.pitch), float(actual.rotation.roll), float(actual.rotation.yaw),
        )
        if self.lane_refresh_count < int(self.config.get("lane_refreshes", 6)):
            self._sample_lanes()
            self.lane_refresh_count += 1
        self._save_latest_sensor_frames(frame)
        self._record_telemetry(time_s, frame, pose, surface_values)
        return frame

    def _set_spectator(self, pose):
        view = int(self.config.get("view_mode", 1))
        yaw = math.radians(pose[5])
        if view == 1:
            offset = (0.0, -0.4, 1.2)
            x_value = pose[0] + offset[0] * math.cos(yaw) - offset[1] * math.sin(yaw)
            y_value = pose[1] + offset[0] * math.sin(yaw) + offset[1] * math.cos(yaw)
            transform = self.carla.Transform(
                self.carla.Location(x=x_value, y=y_value, z=pose[2] + offset[2]),
                self.carla.Rotation(yaw=pose[5]),
            )
        else:
            side, back, height = 7.0, -4.0, 6.0
            x_value = pose[0] + back * math.cos(yaw) - side * math.sin(yaw)
            y_value = pose[1] + back * math.sin(yaw) + side * math.cos(yaw)
            transform = self.carla.Transform(
                self.carla.Location(x=x_value, y=y_value, z=pose[2] + height),
                self.carla.Rotation(pitch=-35.0, yaw=pose[5] - 90.0),
            )
        self.spectator.set_transform(transform)

    def sample_surface(self, state):
        """执行四轮向下射线并生成CarSim所需ZGND、MUX和MUY。"""
        surface = self.config.get("surface", {})
        mode = str(surface.get("mode", "baseline_no_props"))
        pose = self._mapped_pose(state)
        tire_x = [state["tire_x_" + wheel] for wheel in WHEEL_ORDER]
        tire_y = [state["tire_y_" + wheel] for wheel in WHEEL_ORDER]
        mapped_x, mapped_y = self.mapper.map_tires(tire_x, tire_y)
        ray_pairs = [
            (
                self.carla.Location(x=x_value, y=y_value, z=pose[2] + 3.0),
                self.carla.Location(x=x_value, y=y_value, z=pose[2] - 30.0),
            )
            for x_value, y_value in zip(mapped_x, mapped_y)
        ]
        # 并发查询的四轮结果属于同一个路面更新事件。
        if self.raycast_executor is None:
            ray_results = [self.world.cast_ray(start, end) for start, end in ray_pairs]
        else:
            ray_results = list(
                self.raycast_executor.map(self._cast_ray_pair, ray_pairs)
            )
        road_mu = float(surface.get("road_friction", 1.0))
        target_mu = float(surface.get("target_friction", 0.3))
        mound_mu = float(surface.get("mound_friction", 1.0))
        mound_scale = float(surface.get("mound_z_scale", 1.0))
        mound_radius = float(surface.get("mound_detection_radius_m", 2.0))
        tolerance = float(surface.get("detection_tolerance_m", 0.0))
        semantic_label = int(surface.get("target_semantic_label", 3))
        mound_positions = surface.get("mound_positions", [[9.5, 40.0]])
        results = []
        for index, (x_value, y_value) in enumerate(zip(mapped_x, mapped_y)):
            hits = ray_results[index]
            final_z = (
                self.initial_ground[index]
                if self.initial_ground[index] is not None
                else self.cached_tire_z[index]
            )
            final_mu, detected = road_mu, 0.0
            status = "MISS"
            surface_mu_found = False
            for hit in hits:
                try:
                    label = int(hit.label)
                except Exception:
                    label = -1
                if label == 10:
                    continue
                hit_x, hit_y, hit_z = float(hit.location.x), float(hit.location.y), float(hit.location.z)
                if label in (6, 7, 8):
                    status = "ROAD"
                    final_z = hit_z
                    if not surface_mu_found:
                        final_mu, detected = road_mu, 0.0
                    break
                if mode == "baseline_no_props":
                    status = "SKIP_NONROAD"
                    continue
                if mode == "low_mu_props" and label == semantic_label:
                    if any(self.point_in_obb(hit_x, hit_y, obb, tolerance) for obb in self.prop_obbs):
                        final_mu, detected = target_mu, 1.0
                        status = "ROAD_PROP"
                        surface_mu_found = True
                    continue
                if mode == "mound" and any(
                    math.hypot(hit_x - float(x), hit_y - float(y)) <= mound_radius
                    for x, y in mound_positions
                ):
                    status = "MOUND"
                    final_mu, detected = mound_mu, 0.0
                    if self.initial_ground[index] is not None:
                        final_z = self.initial_ground[index] + (
                            hit_z - self.initial_ground[index]
                        ) * mound_scale
                    else:
                        final_z = hit_z
                    break
                status = "SKIP_NONROAD"
            if status in ("MISS", "SKIP_NONROAD", "ROAD_PROP"):
                final_z = (
                    self.initial_ground[index]
                    if self.initial_ground[index] is not None else 0.0
                )
            if mode == "baseline_no_props":
                final_mu, detected = road_mu, 0.0
            if not math.isfinite(float(final_z)):
                final_z = 0.0
            self.cached_tire_z[index] = final_z
            if self.initial_ground[index] is None and status == "ROAD":
                self.initial_ground[index] = final_z
            relative_z = (
                final_z - self.initial_ground[index]
                if self.initial_ground[index] is not None else 0.0
            )
            alpha = float(surface.get("filter_alpha", 1.0))
            self.filtered_z[index] = self.filtered_z[index] * (1.0 - alpha) + relative_z * alpha
            results.append((self.filtered_z[index], final_mu, detected))
            self.last_target_detect[index] = detected
        controls = {}
        for index, wheel in enumerate(WHEEL_ORDER):
            controls["road_z_" + wheel] = results[index][0]
            controls["mu_x_" + wheel] = results[index][1]
            controls["mu_y_" + wheel] = results[index][1]
        return controls

    def _cast_ray_pair(self, endpoints):
        return self.world.cast_ray(endpoints[0], endpoints[1])

    def _sample_lanes(self):
        """从车辆所在waypoint向前采样中心线及左右道路边界。"""
        waypoint = self.map.get_waypoint(self.vehicle.get_location())
        center, left, right = [], [], []
        count = int(self.config.get("lane_sample_points", 50))
        distance = float(self.config.get("lane_sample_distance_m", 2.0))
        for _index in range(count):
            if waypoint is None:
                break
            location = waypoint.transform.location
            vector = waypoint.transform.get_right_vector()
            half_width = float(waypoint.lane_width) / 2.0
            center.append((float(location.x), float(location.y), float(location.z)))
            left.append((float(location.x - vector.x * half_width), float(location.y - vector.y * half_width), float(location.z - vector.z * half_width)))
            right.append((float(location.x + vector.x * half_width), float(location.y + vector.y * half_width), float(location.z + vector.z * half_width)))
            following = waypoint.next(distance)
            waypoint = following[0] if following else None
        self.lanes = {"center": center, "left": left, "right": right}

    def _open_telemetry(self):
        os.makedirs(self.output_root, exist_ok=True)
        path = os.path.join(self.output_root, "carla_frames.csv")
        self.csv_stream = open(path, "w", newline="", encoding="utf-8")
        fields = ["time_s", "carla_frame", "x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "yaw_deg"]
        fields += [prefix + "_" + wheel for prefix in ("road_z", "mu_x", "detect") for wheel in WHEEL_ORDER]
        fields += ["sensor_frame_" + name for name in sorted(self.sensors)]
        self.csv_writer = csv.DictWriter(self.csv_stream, fieldnames=fields)
        self.csv_writer.writeheader()

    def _record_telemetry(self, time_s, frame, pose, surface_values):
        row = dict(zip(("x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "yaw_deg"), pose))
        row.update({"time_s": float(time_s), "carla_frame": int(frame)})
        for index, wheel in enumerate(WHEEL_ORDER):
            row["road_z_" + wheel] = surface_values["road_z_" + wheel]
            row["mu_x_" + wheel] = surface_values["mu_x_" + wheel]
            row["detect_" + wheel] = self.last_target_detect[index]
        for name, receiver in self.sensors.items():
            measurement = receiver.get()
            row["sensor_frame_" + name] = (
                int(measurement.frame) if measurement is not None else ""
            )
        self.csv_writer.writerow(row)
        self.csv_stream.flush()

    def _save_latest_sensor_frames(self, frame):
        sensor_config = self.config.get("sensors", {})
        if not sensor_config.get("save", False):
            return
        for name, receiver in self.sensors.items():
            measurement = receiver.get()
            if measurement is None:
                continue
            directory = os.path.join(self.output_root, "sensors", name)
            os.makedirs(directory, exist_ok=True)
            if name == "lidar":
                with open(os.path.join(directory, "{:06d}.bin".format(frame)), "wb") as stream:
                    stream.write(bytes(measurement.raw_data))
            else:
                measurement.save_to_disk(os.path.join(directory, "{:06d}.png".format(frame)))

    def close(self):
        """销毁本次actor、关闭线程，并恢复进入仿真前的CARLA世界设置。"""
        if self.raycast_executor is not None:
            self.raycast_executor.shutdown(wait=True)
            self.raycast_executor = None
        if self.csv_stream is not None:
            self.csv_stream.close()
            self.csv_stream = None
        for actor in reversed(self.actors):
            try:
                if "sensor." in actor.type_id:
                    actor.stop()
            except Exception:
                pass
        actor_ids = [actor.id for actor in self.actors if getattr(actor, "is_alive", False)]
        if self.client is not None and actor_ids:
            try:
                self.client.apply_batch([self.carla.command.DestroyActor(actor_id) for actor_id in actor_ids])
            except Exception:
                pass
        self.actors = []
        if self.world is not None and self.original_settings is not None:
            try:
                settings = self.world.get_settings()
                settings.synchronous_mode = self.original_settings["synchronous_mode"]
                settings.fixed_delta_seconds = self.original_settings["fixed_delta_seconds"]
                settings.no_rendering_mode = self.original_settings["no_rendering_mode"]
                self.world.apply_settings(settings)
            except Exception:
                pass
