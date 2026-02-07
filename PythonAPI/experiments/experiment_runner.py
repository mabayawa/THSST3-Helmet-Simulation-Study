import sys
import os
import random

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import carla
from carla.command import SpawnActor, SetAutopilot, FutureActor, DestroyActor
import pygame
import time
import math
import asyncio
import websockets
import threading
import weakref
import json
from logger import ExperimentLogger
from phase_manager import PhaseManager
from joystick_controller import JoystickController
from hud import HUD

# ----------------------------
# User input for phase
# ----------------------------
while True:
    try:
        phase_id = int(
            input(
                "Enter phase of study (1 = Baseline, 2 = Assisted-A, 3 = Assisted-H, 4-Assisted-AH): "
            )
        )
        if phase_id in [1, 2, 3, 4]:
            break
        else:
            print("Please enter 1, 2, 3 or 4")
    except ValueError:
        print("Please enter a number: 1-4")

phase_name = "Baseline"
if phase_id == 2:
    phase_name = "Assisted-A"
elif phase_id == 3:
    phase_name = "Assisted-H"
elif phase_id == 4:
    phase_name = "Assisted-AH"

waypoint_index = 0

# ----------------------------
# CARLA setup
# ----------------------------
CARLA_HOST = "localhost"
CARLA_PORT = 2000
PHASE_TIME_LIMIT = 180
WAYPOINT_RADIUS = 8.0
MIN_START_DISTANCE = 30.0
SCENARIO_BUFFER_DISTANCE = 80.0
WINDOW_WIDTH = 3440
WINDOW_HEIGHT = 1440
sensors = []

client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(10.0)
world = client.get_world()
bp_lib = world.get_blueprint_library()

# ----------------------------
# WebSocket CONFIG
# ----------------------------
WS_ENABLED = phase_id != 1
WS_HOST = "10.0.0.126"
WS_PORT = 8765
SEND_RATE_HZ = 20
cur_speed = 0.0
latest_payload = {}
ws_clients = set()
ws_running = True


# ----------------------------
# WebSocket SERVER
# ----------------------------
async def ws_handler(websocket):
    print("[WS] Client connected")
    ws_clients.add(websocket)
    try:
        while ws_running:
            await asyncio.sleep(0.1)
    finally:
        ws_clients.remove(websocket)
        print("[WS] Client disconnected")


async def ws_broadcast():
    if not WS_ENABLED:
        return
    global cur_speed
    interval = 1.0 / SEND_RATE_HZ
    while ws_running:
        if ws_clients:
            msg = json.dumps(latest_payload)
            await asyncio.gather(
                *[client.send(msg) for client in ws_clients], return_exceptions=True
            )
        await asyncio.sleep(interval)


def start_ws_server():
    async def runner():
        async with websockets.serve(ws_handler, WS_HOST, WS_PORT):
            print(f"[WS] Server running on ws://{WS_HOST}:{WS_PORT}")
            await ws_broadcast()  # keep running

    asyncio.run(runner())


# ----------------------------
# Set synchronous mode
# ----------------------------
settings = world.get_settings()
settings.synchronous_mode = False
settings.no_rendering_mode = False
world.apply_settings(settings)

# Traffic Manager
TM_PORT = 8000
tm = client.get_trafficmanager(TM_PORT)
tm.set_synchronous_mode(False)
tm.set_hybrid_physics_mode(True)
tm.set_global_distance_to_leading_vehicle(3.0)
tm.global_percentage_speed_difference(10)  # slightly slower traffic
tm.set_respawn_dormant_vehicles(True)
tm.set_random_device_seed(42)

# Spawn motorcycle
vehicle_bp = (
    bp_lib.find("vehicle.tesla.model3")
    if "vehicle.tesla.model3" in [bp.id for bp in bp_lib]
    else bp_lib.filter("vehicle.*")[0]
)

spawn_points = world.get_map().get_spawn_points()
while not spawn_points:
    print("Waiting for spawn points to load...")
    time.sleep(0.5)
    spawn_points = world.get_map().get_spawn_points()
vehicle = None
for sp in spawn_points:
    try:
        vehicle = world.spawn_actor(vehicle_bp, sp)
        break
    except RuntimeError:
        continue

if vehicle is None:
    raise RuntimeError("No free spawn point available!")

# Wake up physics
vehicle.set_simulate_physics(True)
vehicle.apply_control(carla.VehicleControl(throttle=0.001))


# ----------------------------
# Spawn traffic (cars + walkers) if none exists
# ----------------------------
VEHICLE_NUM = 30
WALKER_NUM = 10
vehicles = world.get_actors().filter("vehicle.*")
walkers = world.get_actors().filter("walker.pedestrian.*")

spawned_vehicles = []
spawned_walkers = []

spawn_points = world.get_map().get_spawn_points()
vehicle_bps = bp_lib.filter("vehicle.*")
walker_bps = bp_lib.filter("walker.pedestrian.*")
for i, sp in enumerate(spawn_points[:VEHICLE_NUM]):
    bp = vehicle_bps[i % len(vehicle_bps)]
    veh = world.try_spawn_actor(bp, sp)
    if veh:
        veh.set_autopilot(True, TM_PORT)
        tm.auto_lane_change(veh, True)
        tm.ignore_lights_percentage(veh, 0)
        tm.ignore_signs_percentage(veh, 0)
        tm.ignore_vehicles_percentage(veh, 0)
        tm.vehicle_percentage_speed_difference(veh, random.randint(-10, 0))
        spawned_vehicles.append(veh)

walker_list = []
walker_controllers = []
for _ in range(WALKER_NUM):
    loc = world.get_random_location_from_navigation()
    walker_bp = random.choice(walker_bps)
    walker = world.try_spawn_actor(walker_bp, carla.Transform(loc))
    if walker:
        spawned_walkers.append(walker)
        # Create walker controller
        walker_controller_bp = bp_lib.find("controller.ai.walker")
        walker_controller = world.spawn_actor(
            walker_controller_bp, carla.Transform(), attach_to=walker
        )
        walker_controller.start()
        walker_controller.go_to_location(random.choice(spawn_points).location)
        walker_controller.set_max_speed(random.uniform(0.8, 1.4))
        walker_controllers.append(walker_controller)


# ----------------------------
# Initialize Pygame window
# ----------------------------
pygame.init()
clock = pygame.time.Clock()
TARGET_FPS = 60
display = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
hud = HUD(WINDOW_WIDTH, WINDOW_HEIGHT)
last_hud_cue = None
pygame.display.set_caption("CARLA Experiment")

# Attach a camera to the vehicle
left_mirror_surface = None
right_mirror_surface = None
rear_mirror_surface = None
SIDE_MIRROR_W = 360
SIDE_MIRROR_H = 240
REAR_MIRROR_W = 600
REAR_MIRROR_H = 200
LEFT_MIRROR_POS = (60, 720)  # left, mid-low
RIGHT_MIRROR_POS = (WINDOW_WIDTH - 420, 720)  # right, mid-low
REAR_MIRROR_POS = ((WINDOW_WIDTH - 600) // 2, 120)
camera_bp = bp_lib.find("sensor.camera.rgb")
camera_bp.set_attribute("image_size_x", str(WINDOW_WIDTH))
camera_bp.set_attribute("image_size_y", str(WINDOW_HEIGHT))
camera_bp.set_attribute("fov", "125")
camera_transform = carla.Transform(carla.Location(x=1.5, z=2.4))
camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)

mirror_bp = bp_lib.find("sensor.camera.rgb")
mirror_bp.set_attribute("image_size_x", "400")
mirror_bp.set_attribute("image_size_y", "300")
mirror_bp.set_attribute("fov", "110")

# Spawn mirror cameras
left_mirror_tf = carla.Transform(
    carla.Location(x=0.6, y=-1.05, z=1.35), carla.Rotation(yaw=180)
)
left_mirror_cam = world.spawn_actor(mirror_bp, left_mirror_tf, attach_to=vehicle)

right_mirror_tf = carla.Transform(
    carla.Location(x=0.6, y=1.05, z=1.35), carla.Rotation(yaw=180)
)
right_mirror_cam = world.spawn_actor(mirror_bp, right_mirror_tf, attach_to=vehicle)

rear_mirror_tf = carla.Transform(
    carla.Location(x=-0.1, y=0.0, z=1.55), carla.Rotation(yaw=180)
)
rear_mirror_cam = world.spawn_actor(mirror_bp, rear_mirror_tf, attach_to=vehicle)


def image_to_surface(image):
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(image.raw_data, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    arr = arr[:, :, :3][:, :, ::-1]
    return surfarray.make_surface(arr.swapaxes(0, 1))


# Helper function to display camera images
def display_image(image, display_surface):
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(image.raw_data, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    arr = arr[:, :, :3][:, :, ::-1]

    surf = surfarray.make_surface(arr.swapaxes(0, 1))
    display_surface.blit(surf, (0, 0))
    if left_mirror_surface:
        display_surface.blit(
            pygame.transform.scale(left_mirror_surface, (360, 240)), (60, 720)
        )

    if right_mirror_surface:
        display_surface.blit(
            pygame.transform.scale(right_mirror_surface, (360, 240)),
            (WINDOW_WIDTH - 420, 720),
        )

    if rear_mirror_surface:
        display_surface.blit(
            pygame.transform.scale(rear_mirror_surface, (500, 220)),
            ((WINDOW_WIDTH - 500) // 2, 160),
        )
    # Draw HUD last (overlay)
    hud.draw(display_surface)

    pygame.display.flip()


camera.listen(lambda image: display_image(image, display))

left_mirror_cam.listen(
    lambda img: globals().__setitem__("left_mirror_surface", image_to_surface(img))
)

right_mirror_cam.listen(
    lambda img: globals().__setitem__("right_mirror_surface", image_to_surface(img))
)

rear_mirror_cam.listen(
    lambda img: globals().__setitem__("rear_mirror_surface", image_to_surface(img))
)


pygame.mixer.pre_init(frequency=44100, size=-16, channels=2, buffer=1024)
pygame.init()
engine_sound = pygame.mixer.Sound("sounds/engine_drive.wav")
engine_sound.set_volume(0.4)
# Initialize joystick and logger
# joystick_controller = JoystickController(vehicle, config_path="wheel_config.ini")
joystick_controller = JoystickController(vehicle)
logger = ExperimentLogger()
manager = PhaseManager(world, vehicle, joystick_controller, logger)


# ----------------------------
# Route & Scenarios
# ----------------------------
carla_map = world.get_map()

# Scenario waypoints (hardcoded, far apart)
WAYPOINT_SETS = {
    1: [
        carla_map.get_waypoint(carla.Location(x=-8, y=45, z=0)),
        carla_map.get_waypoint(carla.Location(x=-64, y=-2, z=0)),
        carla_map.get_waypoint(carla.Location(x=-85, y=120, z=0)),
        carla_map.get_waypoint(carla.Location(x=-19, y=138, z=0)),
        carla_map.get_waypoint(carla.Location(x=173, y=80, z=0)),
        carla_map.get_waypoint(carla.Location(x=217, y=63, z=0)),
        carla_map.get_waypoint(carla.Location(x=20, y=193, z=0)),
        carla_map.get_waypoint(carla.Location(x=-77, y=148, z=0)),
        carla_map.get_waypoint(carla.Location(x=-143, y=8, z=0)),
        carla_map.get_waypoint(carla.Location(x=-100, y=-136, z=0)),
        carla_map.get_waypoint(carla.Location(x=-14, y=-193, z=0)),
        carla_map.get_waypoint(carla.Location(x=-7, y=-91, z=0)),
    ],
    2: [
        carla_map.get_waypoint(carla.Location(x=-8, y=45, z=0)),
        carla_map.get_waypoint(carla.Location(x=-12, y=118, z=0)),
        carla_map.get_waypoint(carla.Location(x=-62, y=131, z=0)),
        carla_map.get_waypoint(carla.Location(x=245, y=81, z=0)),
        carla_map.get_waypoint(carla.Location(x=168, y=-207, z=0)),
        carla_map.get_waypoint(carla.Location(x=148, y=-149, z=6)),
        carla_map.get_waypoint(carla.Location(x=148, y=-85, z=8)),
        carla_map.get_waypoint(carla.Location(x=97, y=-77, z=8)),
        carla_map.get_waypoint(carla.Location(x=85, y=-120, z=0)),
        carla_map.get_waypoint(carla.Location(x=-20, y=-138, z=0)),
        carla_map.get_waypoint(carla.Location(x=-8, y=-102, z=0)),
    ],
    3: [
        carla_map.get_waypoint(carla.Location(x=-8, y=45, z=0)),
        carla_map.get_waypoint(carla.Location(x=-63, y=-2, z=0)),
        carla_map.get_waypoint(carla.Location(x=-73, y=-122, z=0)),
        carla_map.get_waypoint(carla.Location(x=-15, y=-194, z=0)),
        carla_map.get_waypoint(carla.Location(x=69, y=-190, z=0)),
        carla_map.get_waypoint(carla.Location(x=78, y=-149, z=7)),
        carla_map.get_waypoint(carla.Location(x=74, y=-19, z=8)),
        carla_map.get_waypoint(carla.Location(x=59, y=-4, z=8)),
        carla_map.get_waypoint(carla.Location(x=216, y=11, z=0)),
        carla_map.get_waypoint(carla.Location(x=232, y=42, z=0)),
        carla_map.get_waypoint(carla.Location(x=28, y=191, z=0)),
        carla_map.get_waypoint(carla.Location(x=5, y=149, z=0)),
        carla_map.get_waypoint(carla.Location(x=172, y=83, z=0)),
        carla_map.get_waypoint(carla.Location(x=217, y=63, z=0)),
        carla_map.get_waypoint(carla.Location(x=246, y=-160, z=0)),
        carla_map.get_waypoint(carla.Location(x=166, y=-204, z=0)),
        carla_map.get_waypoint(carla.Location(x=146, y=-150, z=6)),
        carla_map.get_waypoint(carla.Location(x=97, y=-137, z=8)),
        carla_map.get_waypoint(carla.Location(x=21, y=-137, z=8)),
        carla_map.get_waypoint(carla.Location(x=-8, y=-102, z=0)),
    ],
    4: [
        carla_map.get_waypoint(carla.Location(x=-8, y=45, z=0)),
        carla_map.get_waypoint(carla.Location(x=-64, y=-2, z=0)),
        carla_map.get_waypoint(carla.Location(x=-126, y=42, z=0)),
        carla_map.get_waypoint(carla.Location(x=-142, y=9, z=0)),
        carla_map.get_waypoint(carla.Location(x=-100, y=-136, z=0)),
        carla_map.get_waypoint(carla.Location(x=-16, y=-195, z=0)),
        carla_map.get_waypoint(carla.Location(x=70, y=-195, z=0)),
        carla_map.get_waypoint(carla.Location(x=138, y=-195, z=0)),
        carla_map.get_waypoint(carla.Location(x=221, y=-20, z=0)),
        carla_map.get_waypoint(carla.Location(x=228, y=41, z=0)),
        carla_map.get_waypoint(carla.Location(x=187, y=58, z=0)),
        carla_map.get_waypoint(carla.Location(x=17, y=-128, z=0)),
        carla_map.get_waypoint(carla.Location(x=-61, y=-129, z=0)),
        carla_map.get_waypoint(carla.Location(x=-142, y=9, z=0)),
        carla_map.get_waypoint(carla.Location(x=-100, y=0, z=0)),
        carla_map.get_waypoint(carla.Location(x=-172, y=-122, z=0)),
        carla_map.get_waypoint(carla.Location(x=-13, y=-131, z=0)),
        carla_map.get_waypoint(carla.Location(x=-5, y=-82, z=0)),
    ],
}
scenario_waypoints = WAYPOINT_SETS[phase_id]
SCENARIO_SETS = {
    1: [
        "Turn Right at the First Exit",
        "Turn Left",
        "Turn Left",
        "Go Straight",
        "Turn Right",
        "Turn Right",
        "Go Straight",
        "Turn Left",
        "Go Straight",
        "Turn Left",
        "Turn Right",
        "Park on the Right Side",
    ],
    2: [
        "Go Straight at the Second Exit",
        "Turn Right",
        "Turn Left",
        "Go Straight",
        "Turn Left",
        "Go Straight",
        "Turn Right",
        "Turn Right",
        "Turn Left",
        "Turn Left",
        "Park on the Right Side",
    ],
    3: [
        "Turn Right at the First Exit",
        "Turn Right",
        "Go Straight",
        "Go Straight",
        "Turn Right",
        "Go Straight",
        "Turn Right",
        "Make a U-Turn at the U-Turn Slot",
        "Turn Right",
        "Go Straight",
        "Turn Right",
        "Turn Right",
        "Turn Right",
        "Turn Left",
        "Go Left at the end of the tunnel",
        "Turn Left",
        "Turn Right",
        "Go Straight",
        "Turn Left",
        "Park on the Right Side",
    ],
    4: [
        "Turn Right at the First Exit",
        "Turn Slightly Left",
        "Turn Right",
        "Go Straight",
        "Turn Left",
        "Go Straight",
        "Go Straight",
        "Go Straight",
        "Go Straight",
        "Turn Right",
        "Turn Left",
        "Go Straight",
        "Go Straight",
        "Turn Right",
        "Turn Left",
        "Turn Right",
        "Turn Right",
        "Park on the Right Side",
    ],
}
scenario_meta = SCENARIO_SETS[phase_id]


# ==============================
# UTILS
# ==============================
def approaching_landmark(world, vehicle, max_distance=25.0):
    """
    Detects pedestrian crossing / junction / stoplight ahead
    """
    vehicle_loc = vehicle.get_location()
    vehicle_wp = world.get_map().get_waypoint(vehicle_loc)

    landmarks = world.get_map().get_all_landmarks()
    for lm in landmarks:
        lm_type = lm.type.lower()
        if any(k in lm_type for k in ["crosswalk", "stop", "trafficlight"]):
            if vehicle_loc.distance(lm.transform.location) < max_distance:
                return "PEDESTRIAN"

    return None


def spawn_pedestrian_at(world, wp_loc, bp_lib, max_speed=1.2):
    """Try to spawn a pedestrian near the given waypoint location.
    Returns the spawned pedestrian actor or None on failure.
    """
    ped_bp = random.choice(bp_lib.filter("walker.pedestrian.*"))
    ped_location = carla.Location(
        x=wp_loc.x + random.uniform(-2, 2),
        y=wp_loc.y + random.uniform(-2, 2),
        z=wp_loc.z,
    )
    ped_tf = carla.Transform(ped_location)
    ped = world.try_spawn_actor(ped_bp, ped_tf)
    if ped:
        ped_ctrl_bp = bp_lib.find("controller.ai.walker")
        ped_controller = world.spawn_actor(
            ped_ctrl_bp, carla.Transform(), attach_to=ped
        )
        ped_controller.start()
        cross_target = carla.Location(
            x=wp_loc.x + random.uniform(-5, 5),
            y=wp_loc.y + random.choice([-5, 5]),
            z=wp_loc.z,
        )
        ped_controller.go_to_location(cross_target)
        ped_controller.set_max_speed(max_speed)
    return ped


scenario_triggered = [False] * len(scenario_meta)

waypoint_index = 0
pedestrian = None
ped_spawned = False
TRIGGER_DISTANCE = 30.0
TOLERANCE_KMH = 7.0
TOLERANCE_ACCEL = -1.0
speed_violation_active = False
max_speed_during_violation = 0.0
traffic_violation_active = False
violation_speed_limit = 0.0
violation_location = None
# Reaction logging helpers
violation_pending = False
violation_type = None
violation_start_time = 0.0
violation_baseline_control = None
violation_reaction_logged = False
REACTION_WINDOW = 3.0  # seconds to wait for a reaction
# ----------------------------
# Main Loop for Phases
# ----------------------------
start_time = None
end_time = None
if waypoint_index < len(scenario_meta):
    hud.set_direction(scenario_meta[waypoint_index])
try:
    start_time = time.time()
    logger.log(phase_id, "START", 0, "PHASE_START", phase_name)
    print(f"Starting Phase {phase_id} ({phase_name})")
    elapsed = 0.0
    # --------------------------
    # Start WebSocket server
    # --------------------------
    if WS_ENABLED:
        ws_thread = threading.Thread(target=start_ws_server, daemon=True)
        ws_thread.start()
    while True:
        reacted = False
        hud_cue_time = None
        last_hud_cue = None
        hud_direction = ""
        hud_scenario = ""
        engine_sound.play(loops=-1)
        last_audio_update = 0
        for event in pygame.event.get():
            if event.type == pygame.QUIT or (
                event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
            ):
                end_time = time.time()
                duration = end_time - start_time
                print(
                    f"Phase {phase_name} completed. Duration: {duration:.2f} seconds."
                )
                logger.log(phase_id, "STOP", duration, "PHASE_STOP", phase_name)
                raise KeyboardInterrupt

        clock.tick_busy_loop(60)
        world.wait_for_tick()
        pygame.event.pump()  # Keep pygame responsive
        control = joystick_controller.get_control()  # Apply joystick inputs
        vehicle.apply_control(control)

        vehicle_loc = vehicle.get_location()
        speed = vehicle.get_velocity()
        cur_speed = 3.6 * math.sqrt(speed.x**2 + speed.y**2 + speed.z**2)
        if time.time() - last_audio_update > 0.1:
            volume = min(1.0, cur_speed / 80.0)
            engine_sound.set_volume(volume)
            last_audio_update = time.time()

        # ----------------------------
        # Traffic light violation check
        # ----------------------------
        if vehicle.is_at_traffic_light():
            tl_state = vehicle.get_traffic_light_state()  # RED, YELLOW, GREEN, UNKNOWN
            accel = vehicle.get_acceleration()
            tf = vehicle.get_transform()
            forward = tf.get_forward_vector()
            longitudinal_accel = (
                accel.x * forward.x + accel.y * forward.y + accel.z * forward.z
            )

            if (
                tl_state == carla.TrafficLightState.Red
                and cur_speed > TOLERANCE_KMH
                and longitudinal_accel > TOLERANCE_ACCEL
            ):
                if not traffic_violation_active:
                    # Vehicle running a red light
                    violation_details = (
                        f"TrafficLight Violation at {vehicle.get_location()}"
                    )
                    print(violation_details)
                    logger.log(
                        phase_id,
                        "TRAFFIC_LIGHT",
                        cur_speed,
                        "RED_LIGHT_VIOLATION",
                        violation_details,
                    )
                    # start reaction monitoring
                    violation_pending = True
                    violation_type = "TRAFFIC_LIGHT"
                    violation_start_time = time.time()
                    violation_baseline_control = {
                        "throttle": control.throttle if control else 0.0,
                        "brake": control.brake if control else 0.0,
                        "steer": control.steer if control else 0.0,
                        "hand_brake": control.hand_brake if control else False,
                    }
                    violation_reaction_logged = False
                    traffic_violation_active = True
                    # hud.set_alert("RED LIGHT VIOLATION!")  # Optional: show on HUD

            elif (
                tl_state == carla.TrafficLightState.Yellow
                and cur_speed > TOLERANCE_KMH
                and not traffic_violation_active
            ):
                logger.log(
                    phase_id,
                    "TRAFFIC_LIGHT",
                    cur_speed,
                    "YELLOW_LIGHT_PASS",
                    f"Passed yellow at {vehicle.get_location()}",
                )
                traffic_violation_active = True
        else:
            traffic_violation_active = False
        hud_direction = scenario_meta[waypoint_index]
        # ----------------------------
        # Waypoint guidance
        # ----------------------------
        if waypoint_index < len(scenario_waypoints):
            target_wp = scenario_waypoints[waypoint_index]
            wp_loc = target_wp.transform.location
            dist = vehicle_loc.distance(wp_loc)

            if dist < WAYPOINT_RADIUS:
                waypoint_index += 1
                reacted = False
                pass

                if waypoint_index < len(scenario_waypoints):
                    hud.set_direction(scenario_meta[waypoint_index])
            else:
                # Only trigger scenario if user traveled buffer distance from previous
                if (
                    waypoint_index == 1
                    and not pedestrian
                    and not scenario_triggered[waypoint_index]
                ):
                    dist_to_wp = vehicle_loc.distance(wp_loc)
                    if dist_to_wp < TRIGGER_DISTANCE:
                        pedestrian = spawn_pedestrian_at(world, wp_loc, bp_lib)
                        if pedestrian:
                            scenario_triggered[waypoint_index] = True
        else:
            hud_direction = "Route complete"
            hud.set_direction(hud_direction)

        # ----------------------------
        # SPEED LIMIT (RIGHT HUD)
        # ----------------------------
        # current_virtual_speed = virtual_speed_limits.get(waypoint_index, 60)
        wp = carla_map.get_waypoint(vehicle.get_location())
        speed_limit = vehicle.get_speed_limit()
        overspeed = cur_speed > speed_limit + TOLERANCE_KMH
        if cur_speed > speed_limit + TOLERANCE_KMH:
            if not speed_violation_active:
                speed_violation_active = True
                max_speed_during_violation = cur_speed
                violation_speed_limit = speed_limit
                print(violation_speed_limit)
                violation_location = vehicle.get_location()
                # start reaction monitoring for speed violation
                violation_pending = True
                violation_type = "SPEED_LIMIT"
                violation_start_time = time.time()
                violation_baseline_control = {
                    "throttle": control.throttle if control else 0.0,
                    "brake": control.brake if control else 0.0,
                    "steer": control.steer if control else 0.0,
                    "hand_brake": control.hand_brake if control else False,
                }
                violation_reaction_logged = False
            else:
                max_speed_during_violation = max(max_speed_during_violation, cur_speed)
        else:
            if speed_violation_active:
                details = f"Speed {max_speed_during_violation:.2f} km/h > limit {violation_speed_limit:.2f} km/h at {violation_location}"
                logger.log(
                    phase_id,
                    "SPEED_LIMIT",
                    max_speed_during_violation,
                    "SPEED_VIOLATION",
                    details,
                )
                print(details)
                # Log resolution of the violation (driver returned under speed limit)
                try:
                    cur_control = {
                        "throttle": control.throttle if control else 0.0,
                        "brake": control.brake if control else 0.0,
                        "steer": control.steer if control else 0.0,
                        "hand_brake": control.hand_brake if control else False,
                    }
                except Exception:
                    cur_control = {}
                resolved_time = time.time() - violation_start_time if violation_start_time else 0.0
                logger.log(
                    phase_id,
                    "SPEED_LIMIT",
                    cur_speed,
                    "REACTION",
                    f"action=VIOLATION_RESOLVED|time={resolved_time:.2f}s|reaction_logged={violation_reaction_logged}|control={cur_control}",
                )
                # clear pending reaction state
                violation_pending = False
                violation_reaction_logged = True
            speed_violation_active = False
            max_speed_during_violation = 0.0
            violation_speed_limit = 0.0
            violation_location = None
        hud.set_speed_limit(speed_limit)
        # HUD Update
        hud.update(vehicle, control)

        # Reaction detection: look for user response after a violation
        if violation_pending and not violation_reaction_logged:
            now = time.time()
            elapsed_react = now - violation_start_time
            cur_control = {
                "throttle": control.throttle if control else 0.0,
                "brake": control.brake if control else 0.0,
                "steer": control.steer if control else 0.0,
                "hand_brake": control.hand_brake if control else False,
            }
            # simple reaction heuristics
            reaction = None
            if (
                cur_control["brake"] - violation_baseline_control.get("brake", 0.0)
                > 0.1
            ):
                reaction = "BRAKE"
            elif (
                violation_baseline_control.get("throttle", 0.0)
                - cur_control["throttle"]
                > 0.2
            ):
                reaction = "REDUCE_THROTTLE"
            elif (
                abs(cur_control["steer"] - violation_baseline_control.get("steer", 0.0))
                > 0.25
            ):
                reaction = "STEER_CHANGE"
            elif cur_control["hand_brake"] and not violation_baseline_control.get(
                "hand_brake", False
            ):
                reaction = "HANDBRAKE"

            if reaction:
                logger.log(
                    phase_id,
                    violation_type,
                    cur_speed,
                    "REACTION",
                    f"action={reaction}|time={elapsed_react:.2f}s|control={cur_control}",
                )
                violation_reaction_logged = True
                violation_pending = False
            elif elapsed_react > REACTION_WINDOW:
                logger.log(
                    phase_id,
                    violation_type,
                    cur_speed,
                    "REACTION",
                    f"action=NO_REACTION|time={elapsed_react:.2f}s|control={cur_control}",
                )
                violation_reaction_logged = True
                violation_pending = False

        speed = vehicle.get_velocity()
        cur_speed = 3.6 * math.sqrt(speed.x**2 + speed.y**2 + speed.z**2)
        alert = approaching_landmark(world, vehicle)
        if WS_ENABLED:
            latest_payload = {
                "phase": phase_id,
                "speed": round(cur_speed, 2),
                "speed_limit": int(speed_limit),
                "overspeed": overspeed,
                "alert": alert,
            }
        elapsed = time.time() - start_time

        # Optional: could also run phase_manager logic here
        # manager.run_phase_step(phase_id)

except KeyboardInterrupt:
    print("Experiment interrupted by user.")
    print(f"Phase {phase_name} completed. Duration: {elapsed:.2f} seconds.")
    logger.log(phase_id, "STOP", duration, "PHASE_STOP", phase_name)
    ws_running = False
    if pedestrian:
        pedestrian.destroy()
    logger.close()
    if camera is not None:
        camera.stop()
        camera.destroy()
    if vehicle is not None:
        vehicle.destroy()
    for veh in spawned_vehicles:
        veh.destroy()
    for walker in spawned_walkers:
        walker.destroy()
    for cam in [left_mirror_cam, right_mirror_cam, rear_mirror_cam]:
        if cam:
            cam.stop()
            cam.destroy()

    pygame.quit()
    print("Experiment completed, all actors destroyed.")

except Exception as e:
    print("FATAL ERROR:", e)
    import traceback

    traceback.print_exc()

finally:
    ws_running = False
    if pedestrian:
        pedestrian.destroy()
    logger.close()
    if camera is not None:
        camera.stop()
        camera.destroy()
    if vehicle is not None:
        vehicle.destroy()
    for veh in spawned_vehicles:
        veh.destroy()
    for walker in spawned_walkers:
        walker.destroy()
    for cam in [left_mirror_cam, right_mirror_cam, rear_mirror_cam]:
        if cam:
            cam.stop()
            cam.destroy()

    pygame.quit()
    print("Experiment completed, all actors destroyed.")
