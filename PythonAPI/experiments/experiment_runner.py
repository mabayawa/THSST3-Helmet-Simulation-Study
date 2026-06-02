"""
experiment_runner.py — CARLA helmet study experiment runner.
"""

import sys
import os
import random
import threading
import asyncio
import json
import math
import time

import numpy as np
import pygame
import pygame.surfarray as surfarray

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import carla
import websockets

from logger import ExperimentLogger
from joystick_controller import JoystickController
from hud import HUD

# ─── Constants ────────────────────────────────────────────────────────────────
CARLA_HOST = "localhost"
CARLA_PORT = 2000
TM_PORT = 8000
WINDOW_WIDTH = 3440
WINDOW_HEIGHT = 1440
TARGET_FPS = 60
VEHICLE_NUM = 30
WALKER_NUM = 10

WAYPOINT_RADIUS = 8.0
TRIGGER_DISTANCE = 30.0
TOLERANCE_KMH = 7.0
TOLERANCE_ACCEL = -1.0
REACTION_WINDOW = 3.0  # seconds to wait for driver reaction after a violation

WS_HOST = "10.0.0.126"
WS_PORT = 8765
SEND_RATE_HZ = 20

PHASE_NAMES = {1: "Baseline", 2: "Assisted-A", 3: "Assisted-H", 4: "Assisted-AH"}

# ─── Route / scenario data ────────────────────────────────────────────────────
SCENARIO_SETS = {
    1: [
        "Turn Right at the First Exit", "Turn Left", "Turn Left", "Go Straight",
        "Turn Right", "Turn Right", "Go Straight", "Turn Left", "Go Straight",
        "Turn Left", "Turn Right", "Park on the Right Side",
    ],
    2: [
        "Go Straight at the Second Exit", "Turn Right", "Turn Left", "Go Straight",
        "Turn Left", "Go Straight", "Turn Right", "Turn Right", "Turn Left",
        "Turn Left", "Park on the Right Side",
    ],
    3: [
        "Turn Right at the First Exit", "Turn Right", "Go Straight", "Go Straight",
        "Turn Right", "Go Straight", "Turn Right", "Make a U-Turn at the U-Turn Slot",
        "Turn Right", "Go Straight", "Turn Right", "Turn Right", "Turn Right",
        "Turn Left", "Go Left at the end of the tunnel", "Turn Left", "Turn Right",
        "Go Straight", "Turn Left", "Park on the Right Side",
    ],
    4: [
        "Turn Right at the First Exit", "Turn Slightly Left", "Turn Right", "Go Straight",
        "Turn Left", "Go Straight", "Go Straight", "Go Straight", "Go Straight",
        "Turn Right", "Turn Left", "Go Straight", "Go Straight", "Turn Right",
        "Turn Left", "Turn Right", "Turn Right", "Park on the Right Side",
    ],
}

# Raw (x, y, z) tuples; converted to carla.Waypoint after connecting
WAYPOINT_LOCS = {
    1: [
        (-8, 45, 0), (-64, -2, 0), (-85, 120, 0), (-19, 138, 0),
        (173, 80, 0), (217, 63, 0), (20, 193, 0), (-77, 148, 0),
        (-143, 8, 0), (-100, -136, 0), (-14, -193, 0), (-7, -91, 0),
    ],
    2: [
        (-8, 45, 0), (-12, 118, 0), (-62, 131, 0), (245, 81, 0),
        (168, -207, 0), (148, -149, 6), (148, -85, 8), (97, -77, 8),
        (85, -120, 0), (-20, -138, 0), (-8, -102, 0),
    ],
    3: [
        (-8, 45, 0), (-63, -2, 0), (-73, -122, 0), (-15, -194, 0),
        (69, -190, 0), (78, -149, 7), (74, -19, 8), (59, -4, 8),
        (216, 11, 0), (232, 42, 0), (28, 191, 0), (5, 149, 0),
        (172, 83, 0), (217, 63, 0), (246, -160, 0), (166, -204, 0),
        (146, -150, 6), (97, -137, 8), (21, -137, 8), (-8, -102, 0),
    ],
    4: [
        (-8, 45, 0), (-64, -2, 0), (-126, 42, 0), (-142, 9, 0),
        (-100, -136, 0), (-16, -195, 0), (70, -195, 0), (138, -195, 0),
        (221, -20, 0), (228, 41, 0), (187, 58, 0), (17, -128, 0),
        (-61, -129, 0), (-142, 9, 0), (-100, 0, 0), (-172, -122, 0),
        (-13, -131, 0), (-5, -82, 0),
    ],
}


def build_waypoints(carla_map, phase_id):
    return [
        carla_map.get_waypoint(carla.Location(x=x, y=y, z=z))
        for x, y, z in WAYPOINT_LOCS[phase_id]
    ]


# ─── CameraManager ────────────────────────────────────────────────────────────

class CameraManager:
    """
    Owns all RGB cameras. Callbacks run on CARLA threads: they only convert raw
    image bytes to a pygame Surface and store the result. The main loop calls
    render() which blits the latest surfaces and flips — all display operations
    stay on the main thread.
    """

    LEFT_MIRROR_SIZE = (360, 240)
    RIGHT_MIRROR_SIZE = (360, 240)
    REAR_MIRROR_SIZE = (500, 220)

    def __init__(self, world, vehicle, display_width, display_height, bp_lib):
        self._lock = threading.Lock()
        self._surfaces = {"main": None, "left": None, "right": None, "rear": None}
        self._cameras = []

        self.left_pos = (60, 720)
        self.right_pos = (display_width - 420, 720)
        self.rear_pos = ((display_width - self.REAR_MIRROR_SIZE[0]) // 2, 160)

        self._spawn_cameras(world, vehicle, display_width, display_height, bp_lib)

    @staticmethod
    def _to_surface(image):
        arr = np.frombuffer(image.raw_data, dtype=np.uint8)
        arr = arr.reshape((image.height, image.width, 4))[:, :, :3][:, :, ::-1]
        return surfarray.make_surface(arr.swapaxes(0, 1))

    def _store(self, key, surface):
        with self._lock:
            self._surfaces[key] = surface

    def _make_camera(self, world, vehicle, bp_lib, width, height, fov, transform):
        bp = bp_lib.find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", str(width))
        bp.set_attribute("image_size_y", str(height))
        bp.set_attribute("fov", str(fov))
        cam = world.spawn_actor(bp, transform, attach_to=vehicle)
        self._cameras.append(cam)
        return cam

    def _spawn_cameras(self, world, vehicle, width, height, bp_lib):
        main = self._make_camera(
            world, vehicle, bp_lib, width, height, 125,
            carla.Transform(carla.Location(x=1.5, z=2.4)),
        )
        main.listen(lambda img: self._store("main", self._to_surface(img)))

        lw, lh = self.LEFT_MIRROR_SIZE
        left = self._make_camera(
            world, vehicle, bp_lib, lw, lh, 110,
            carla.Transform(carla.Location(x=0.6, y=-1.05, z=1.35), carla.Rotation(yaw=180)),
        )
        left.listen(lambda img: self._store("left", self._to_surface(img)))

        rw, rh = self.RIGHT_MIRROR_SIZE
        right = self._make_camera(
            world, vehicle, bp_lib, rw, rh, 110,
            carla.Transform(carla.Location(x=0.6, y=1.05, z=1.35), carla.Rotation(yaw=180)),
        )
        right.listen(lambda img: self._store("right", self._to_surface(img)))

        rew, reh = self.REAR_MIRROR_SIZE
        rear = self._make_camera(
            world, vehicle, bp_lib, rew, reh, 110,
            carla.Transform(carla.Location(x=-0.1, y=0.0, z=1.55), carla.Rotation(yaw=180)),
        )
        rear.listen(lambda img: self._store("rear", self._to_surface(img)))

    def render(self, display, hud):
        """Blit all camera surfaces and draw HUD. Must be called from main thread."""
        with self._lock:
            main = self._surfaces["main"]
            left = self._surfaces["left"]
            right = self._surfaces["right"]
            rear = self._surfaces["rear"]

        if main is None:
            return

        display.blit(main, (0, 0))
        if left:
            display.blit(left, self.left_pos)
        if right:
            display.blit(right, self.right_pos)
        if rear:
            display.blit(rear, self.rear_pos)

        hud.draw(display)
        pygame.display.flip()

    def destroy(self):
        for cam in self._cameras:
            try:
                cam.stop()
                cam.destroy()
            except Exception:
                pass


# ─── ViolationTracker ─────────────────────────────────────────────────────────

class ViolationTracker:
    """Detects speed and traffic-light violations; measures driver reaction time."""

    def __init__(self, logger, phase_id):
        self._log = logger
        self._phase = phase_id

        self._speed_active = False
        self._speed_max = 0.0
        self._speed_limit_at_viol = 0.0
        self._speed_loc = None

        self._traffic_active = False

        self._react_pending = False
        self._react_type = None
        self._react_start = 0.0
        self._react_baseline = {}
        self._react_logged = False

    def update(self, vehicle, control, cur_speed):
        """Call once per frame. Returns the current speed limit."""
        speed_limit = vehicle.get_speed_limit()
        self._check_traffic_light(vehicle, control, cur_speed)
        self._check_speed(vehicle, control, cur_speed, speed_limit)
        self._check_reaction(control, cur_speed)
        return speed_limit

    @staticmethod
    def _snapshot(control):
        return {
            "throttle": control.throttle if control else 0.0,
            "brake": control.brake if control else 0.0,
            "steer": control.steer if control else 0.0,
            "hand_brake": control.hand_brake if control else False,
        }

    def _arm_reaction(self, viol_type, control):
        self._react_pending = True
        self._react_type = viol_type
        self._react_start = time.time()
        self._react_baseline = self._snapshot(control)
        self._react_logged = False

    def _check_traffic_light(self, vehicle, control, cur_speed):
        if not vehicle.is_at_traffic_light():
            self._traffic_active = False
            return

        state = vehicle.get_traffic_light_state()
        accel = vehicle.get_acceleration()
        fwd = vehicle.get_transform().get_forward_vector()
        long_accel = accel.x * fwd.x + accel.y * fwd.y + accel.z * fwd.z

        if (state == carla.TrafficLightState.Red
                and cur_speed > TOLERANCE_KMH
                and long_accel > TOLERANCE_ACCEL
                and not self._traffic_active):
            self._log.log(self._phase, "TRAFFIC_LIGHT", cur_speed,
                          "RED_LIGHT_VIOLATION", f"at {vehicle.get_location()}")
            self._arm_reaction("TRAFFIC_LIGHT", control)
            self._traffic_active = True

        elif (state == carla.TrafficLightState.Yellow
              and cur_speed > TOLERANCE_KMH
              and not self._traffic_active):
            self._log.log(self._phase, "TRAFFIC_LIGHT", cur_speed,
                          "YELLOW_LIGHT_PASS", f"at {vehicle.get_location()}")
            self._traffic_active = True

    def _check_speed(self, vehicle, control, cur_speed, speed_limit):
        overspeed = cur_speed > speed_limit + TOLERANCE_KMH
        if overspeed:
            if not self._speed_active:
                self._speed_active = True
                self._speed_max = cur_speed
                self._speed_limit_at_viol = speed_limit
                self._speed_loc = vehicle.get_location()
                self._arm_reaction("SPEED_LIMIT", control)
            else:
                self._speed_max = max(self._speed_max, cur_speed)
        elif self._speed_active:
            details = (f"Speed {self._speed_max:.2f} km/h > limit "
                       f"{self._speed_limit_at_viol:.2f} km/h at {self._speed_loc}")
            self._log.log(self._phase, "SPEED_LIMIT", self._speed_max, "SPEED_VIOLATION", details)
            resolved = time.time() - self._react_start
            self._log.log(
                self._phase, "SPEED_LIMIT", cur_speed, "REACTION",
                f"action=VIOLATION_RESOLVED|time={resolved:.2f}s|"
                f"reaction_logged={self._react_logged}|control={self._snapshot(control)}",
            )
            self._react_pending = False
            self._react_logged = True
            self._speed_active = False
            self._speed_max = 0.0

    def _check_reaction(self, control, cur_speed):
        if not self._react_pending or self._react_logged:
            return

        elapsed = time.time() - self._react_start
        cur = self._snapshot(control)
        base = self._react_baseline

        reaction = None
        if cur["brake"] - base.get("brake", 0.0) > 0.1:
            reaction = "BRAKE"
        elif base.get("throttle", 0.0) - cur["throttle"] > 0.2:
            reaction = "REDUCE_THROTTLE"
        elif abs(cur["steer"] - base.get("steer", 0.0)) > 0.25:
            reaction = "STEER_CHANGE"
        elif cur["hand_brake"] and not base.get("hand_brake", False):
            reaction = "HANDBRAKE"
        elif elapsed > REACTION_WINDOW:
            reaction = "NO_REACTION"

        if reaction:
            self._log.log(
                self._phase, self._react_type, cur_speed, "REACTION",
                f"action={reaction}|time={elapsed:.2f}s|control={cur}",
            )
            self._react_logged = True
            self._react_pending = False


# ─── WaypointNavigator ────────────────────────────────────────────────────────

class WaypointNavigator:
    """Tracks waypoint progress and triggers per-waypoint scenario events."""

    def __init__(self, world, vehicle, waypoints, scenario_meta, hud, bp_lib):
        self._world = world
        self._vehicle = vehicle
        self._waypoints = waypoints
        self._meta = scenario_meta
        self._hud = hud
        self._bp_lib = bp_lib

        self._index = 0
        self._triggered = [False] * len(scenario_meta)
        self._pedestrian = None

        if self._meta:
            self._hud.set_direction(self._meta[0])

    def update(self, vehicle_loc):
        if self._index >= len(self._waypoints):
            self._hud.set_direction("Route complete")
            return

        wp_loc = self._waypoints[self._index].transform.location
        dist = vehicle_loc.distance(wp_loc)

        if dist < WAYPOINT_RADIUS:
            self._index += 1
            if self._index < len(self._meta):
                self._hud.set_direction(self._meta[self._index])
        elif (self._index == 1
              and self._pedestrian is None
              and not self._triggered[self._index]
              and dist < TRIGGER_DISTANCE):
            self._pedestrian = spawn_pedestrian_at(self._world, wp_loc, self._bp_lib)
            if self._pedestrian:
                self._triggered[self._index] = True

    def destroy(self):
        if self._pedestrian:
            try:
                self._pedestrian.destroy()
            except Exception:
                pass
            self._pedestrian = None


# ─── WSServer ─────────────────────────────────────────────────────────────────

class WSServer:
    """WebSocket server that broadcasts a payload dict to all connected clients."""

    def __init__(self, host, port):
        self._host = host
        self._port = port
        self._payload = {}
        self._clients = set()
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def update_payload(self, payload):
        self._payload = payload

    def stop(self):
        self._running = False

    def _run(self):
        asyncio.run(self._server_main())

    async def _server_main(self):
        async with websockets.serve(self._handle, self._host, self._port):
            print(f"[WS] Server on ws://{self._host}:{self._port}")
            await self._broadcast_loop()

    async def _handle(self, websocket):
        print("[WS] Client connected")
        self._clients.add(websocket)
        try:
            while self._running:
                await asyncio.sleep(0.1)
        finally:
            self._clients.discard(websocket)
            print("[WS] Client disconnected")

    async def _broadcast_loop(self):
        interval = 1.0 / SEND_RATE_HZ
        while self._running:
            if self._clients and self._payload:
                msg = json.dumps(self._payload)
                await asyncio.gather(
                    *[c.send(msg) for c in self._clients], return_exceptions=True
                )
            await asyncio.sleep(interval)


# ─── Helpers ──────────────────────────────────────────────────────────────────

def get_phase_input():
    while True:
        try:
            phase_id = int(input(
                "Enter phase of study (1=Baseline, 2=Assisted-A, 3=Assisted-H, 4=Assisted-AH): "
            ))
            if phase_id in (1, 2, 3, 4):
                return phase_id
            print("Please enter 1, 2, 3, or 4.")
        except ValueError:
            print("Please enter a number.")


def spawn_ego_vehicle(world, bp_lib):
    vehicle_bp = next(
        (bp for bp in bp_lib if bp.id == "vehicle.tesla.model3"),
        bp_lib.filter("vehicle.*")[0],
    )
    for sp in world.get_map().get_spawn_points():
        try:
            v = world.spawn_actor(vehicle_bp, sp)
            v.set_simulate_physics(True)
            v.apply_control(carla.VehicleControl(throttle=0.001))
            return v
        except RuntimeError:
            continue
    raise RuntimeError("No free spawn point available!")


def spawn_traffic(world, client, tm, bp_lib, spawn_points):
    vehicle_bps = bp_lib.filter("vehicle.*")
    walker_bps = bp_lib.filter("walker.pedestrian.*")
    spawned_vehicles = []
    spawned_walkers = []

    # Batch-spawn NPC vehicles in a single round-trip
    batch = [
        carla.command.SpawnActor(vehicle_bps[i % len(vehicle_bps)], sp).then(
            carla.command.SetAutopilot(carla.command.FutureActor, True, TM_PORT)
        )
        for i, sp in enumerate(spawn_points[:VEHICLE_NUM])
    ]
    for res in client.apply_batch_sync(batch, False):
        if not res.error:
            actor = world.get_actor(res.actor_id)
            if actor:
                tm.auto_lane_change(actor, True)
                tm.ignore_lights_percentage(actor, 0)
                tm.ignore_signs_percentage(actor, 0)
                tm.ignore_vehicles_percentage(actor, 0)
                tm.vehicle_percentage_speed_difference(actor, random.randint(-10, 0))
                spawned_vehicles.append(actor)

    ctrl_bp = bp_lib.find("controller.ai.walker")
    for _ in range(WALKER_NUM):
        loc = world.get_random_location_from_navigation()
        walker = world.try_spawn_actor(random.choice(walker_bps), carla.Transform(loc))
        if walker:
            ctrl = world.spawn_actor(ctrl_bp, carla.Transform(), attach_to=walker)
            ctrl.start()
            ctrl.go_to_location(random.choice(spawn_points).location)
            ctrl.set_max_speed(random.uniform(0.8, 1.4))
            spawned_walkers.append((walker, ctrl))

    return spawned_vehicles, spawned_walkers


def spawn_pedestrian_at(world, wp_loc, bp_lib, max_speed=1.2):
    ped_bp = random.choice(bp_lib.filter("walker.pedestrian.*"))
    loc = carla.Location(
        x=wp_loc.x + random.uniform(-2, 2),
        y=wp_loc.y + random.uniform(-2, 2),
        z=wp_loc.z,
    )
    ped = world.try_spawn_actor(ped_bp, carla.Transform(loc))
    if ped:
        ctrl_bp = bp_lib.find("controller.ai.walker")
        ctrl = world.spawn_actor(ctrl_bp, carla.Transform(), attach_to=ped)
        ctrl.start()
        ctrl.go_to_location(carla.Location(
            x=wp_loc.x + random.uniform(-5, 5),
            y=wp_loc.y + random.choice([-5, 5]),
            z=wp_loc.z,
        ))
        ctrl.set_max_speed(max_speed)
    return ped


def check_landmark_ahead(vehicle_loc, cached_landmarks, max_distance=25.0):
    """Scan pre-fetched landmark list — no map query per frame."""
    for lm in cached_landmarks:
        lm_type = lm.type.lower()
        if any(k in lm_type for k in ("crosswalk", "stop", "trafficlight")):
            if vehicle_loc.distance(lm.transform.location) < max_distance:
                return "PEDESTRIAN"
    return None


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    phase_id = get_phase_input()
    phase_name = PHASE_NAMES[phase_id]

    # CARLA
    client = carla.Client(CARLA_HOST, CARLA_PORT)
    client.set_timeout(10.0)
    world = client.get_world()
    bp_lib = world.get_blueprint_library()

    settings = world.get_settings()
    settings.synchronous_mode = False
    settings.no_rendering_mode = False
    world.apply_settings(settings)

    tm = client.get_trafficmanager(TM_PORT)
    tm.set_synchronous_mode(False)
    tm.set_hybrid_physics_mode(True)
    tm.set_global_distance_to_leading_vehicle(3.0)
    tm.global_percentage_speed_difference(10)
    tm.set_respawn_dormant_vehicles(True)
    tm.set_random_device_seed(42)

    vehicle = spawn_ego_vehicle(world, bp_lib)
    spawn_points = world.get_map().get_spawn_points()
    spawned_vehicles, spawned_walkers = spawn_traffic(world, client, tm, bp_lib, spawn_points)

    # Pygame — pre_init must come before init
    pygame.mixer.pre_init(frequency=44100, size=-16, channels=2, buffer=1024)
    pygame.init()
    clock = pygame.time.Clock()
    display = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption("CARLA Experiment")
    hud = HUD(WINDOW_WIDTH, WINDOW_HEIGHT)

    camera_manager = CameraManager(world, vehicle, WINDOW_WIDTH, WINDOW_HEIGHT, bp_lib)

    try:
        engine_sound = pygame.mixer.Sound("sounds/engine_drive.wav")
        engine_sound.set_volume(0.4)
    except Exception:
        engine_sound = None
        print("[WARN] engine_drive.wav not found — running without audio.")

    joystick_controller = JoystickController(vehicle)
    logger = ExperimentLogger()

    carla_map = world.get_map()
    waypoints = build_waypoints(carla_map, phase_id)
    scenario_meta = SCENARIO_SETS[phase_id]

    # Cache landmark list once — the map never changes during the session
    cached_landmarks = carla_map.get_all_landmarks()

    violation_tracker = ViolationTracker(logger, phase_id)
    waypoint_navigator = WaypointNavigator(world, vehicle, waypoints, scenario_meta, hud, bp_lib)
    ws_server = WSServer(WS_HOST, WS_PORT) if phase_id != 1 else None

    # ── Main loop ─────────────────────────────────────────────────────────────
    start_time = time.time()
    last_audio_update = 0.0

    if engine_sound:
        engine_sound.play(loops=-1)

    logger.log(phase_id, "START", 0, "PHASE_START", phase_name)
    print(f"Starting Phase {phase_id} ({phase_name})")

    try:
        while True:
            # 1. Process events — one pump per frame, covers keyboard + joystick
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                    event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
                ):
                    raise KeyboardInterrupt

            # 2. Advance simulation and cap frame rate
            world.wait_for_tick()
            clock.tick(TARGET_FPS)

            # 3. Read controls and apply them
            control = joystick_controller.get_control()
            vehicle.apply_control(control)

            # 4. Cache vehicle state — each attribute is one client round-trip
            vehicle_loc = vehicle.get_location()
            velocity = vehicle.get_velocity()
            cur_speed = 3.6 * math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)

            # 5. Engine audio volume tracks speed
            now = time.time()
            if engine_sound and now - last_audio_update > 0.1:
                engine_sound.set_volume(min(1.0, cur_speed / 80.0))
                last_audio_update = now

            # 6. Violation detection and reaction tracking
            speed_limit = violation_tracker.update(vehicle, control, cur_speed)
            overspeed = cur_speed > speed_limit + TOLERANCE_KMH

            # 7. Waypoint progress and scenario triggers
            waypoint_navigator.update(vehicle_loc)

            # 8. Landmark proximity check (no map query — uses cached list)
            alert = check_landmark_ahead(vehicle_loc, cached_landmarks)

            # 9. WebSocket broadcast (non-blocking update; actual send is async)
            if ws_server:
                ws_server.update_payload({
                    "phase": phase_id,
                    "speed": round(cur_speed, 2),
                    "speed_limit": int(speed_limit),
                    "overspeed": overspeed,
                    "alert": alert,
                })

            # 10. HUD state update
            hud.set_speed_limit(speed_limit)
            hud.update(vehicle, control, speed_kmh=cur_speed)

            # 11. Render — blit + flip always happens on the main thread
            camera_manager.render(display, hud)

    except KeyboardInterrupt:
        duration = time.time() - start_time
        print(f"Phase {phase_name} completed. Duration: {duration:.2f}s")
        logger.log(phase_id, "STOP", duration, "PHASE_STOP", phase_name)

    except Exception as e:
        import traceback
        print("FATAL ERROR:", e)
        traceback.print_exc()

    finally:
        if ws_server:
            ws_server.stop()
        waypoint_navigator.destroy()
        logger.close()
        camera_manager.destroy()

        try:
            vehicle.destroy()
        except Exception:
            pass

        for v in spawned_vehicles:
            try:
                v.destroy()
            except Exception:
                pass

        for walker, ctrl in spawned_walkers:
            try:
                ctrl.stop()
                ctrl.destroy()
                walker.destroy()
            except Exception:
                pass

        pygame.quit()
        print("Experiment completed, all actors destroyed.")


if __name__ == "__main__":
    main()
