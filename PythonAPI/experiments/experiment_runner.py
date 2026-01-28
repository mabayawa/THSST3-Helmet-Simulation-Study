import sys
import os
import random

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import carla
from carla.command import SpawnActor, SetAutopilot, FutureActor, DestroyActor
import pygame
import time
import math
from logger import ExperimentLogger
from phase_manager import PhaseManager
from joystick_controller import JoystickController
from hud import HUD

# ----------------------------
# User input for phase
# ----------------------------
while True:
    try:
        phase_id = int(input("Enter phase of study (1 = Baseline, 2 = Assisted): "))
        if phase_id in [1, 2]:
            break
        else:
            print("Please enter 1 or 2")
    except ValueError:
        print("Please enter a number: 1 or 2")

phase_name = "Baseline" if phase_id == 1 else "Assisted"

waypoint_index = 0
WAYPOINT_RADIUS = 40  # meters

# ----------------------------
# CARLA setup
# ----------------------------
CARLA_HOST = "localhost"
CARLA_PORT = 2000
PHASE_TIME_LIMIT = 180
WAYPOINT_RADIUS = 6.0
MIN_START_DISTANCE = 30.0
SCENARIO_BUFFER_DISTANCE = 80.0
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720


client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(10.0)
world = client.get_world()
bp_lib = world.get_blueprint_library()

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
        tm.vehicle_percentage_speed_difference(veh, random.randint(20, 90))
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
camera_bp = bp_lib.find("sensor.camera.rgb")
camera_bp.set_attribute("image_size_x", str(WINDOW_WIDTH))
camera_bp.set_attribute("image_size_y", str(WINDOW_HEIGHT))
camera_bp.set_attribute("fov", "110")
camera_transform = carla.Transform(carla.Location(x=1.5, z=2.4))
camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)


# Helper function to display camera images
def display_image(image, display_surface):
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(image.raw_data, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    arr = arr[:, :, :3][:, :, ::-1]

    surf = surfarray.make_surface(arr.swapaxes(0, 1))
    display_surface.blit(surf, (0, 0))

    # Draw HUD last (overlay)
    hud.draw(display_surface)

    pygame.display.flip()


camera.listen(lambda image: display_image(image, display))

# Initialize joystick and logger
# joystick_controller = JoystickController(vehicle, config_path="wheel_config.ini")
joystick_controller = JoystickController(vehicle)
logger = ExperimentLogger()
manager = PhaseManager(world, vehicle, joystick_controller, logger)

# ----------------------------
# Route & Scenarios
# ----------------------------
carla_map = world.get_map()
spawn_wp = carla_map.get_waypoint(vehicle.get_location())

# Scenario waypoints (hardcoded, far apart)
scenario_waypoints = [
    carla_map.get_waypoint(carla.Location(x=-87, y=119, z=0)),  # Scenario 1: stoplight
    carla_map.get_waypoint(carla.Location(x=177, y=77, z=0)),  # Scenario 2: pedestrian
    carla_map.get_waypoint(carla.Location(x=800, y=250, z=0)),  # Scenario 3: speed zone
]
scenario_meta = [
    ("Prepare to stop", "STOPLIGHT AHEAD"),
    ("Slow down", "PEDESTRIAN CROSSING"),
    ("Reduce speed", "SPEED ZONE"),
]
virtual_speed_limits = {0: 60, 1: 60, 2: 30}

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
# ----------------------------
# Main Loop for Phases
# ----------------------------
start_time = None
end_time = None
try:
    start_time = time.time()
    logger.log(phase_id, "START", 0, "PHASE_START", phase_name)
    print(f"Starting Phase {phase_id} ({phase_name})")
    elapsed = 0.0
    while True:
        reacted = False
        hud_cue_time = None
        last_hud_cue = None
        hud_direction = ""
        hud_scenario = ""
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
        # ----------------------------
        # Traffic light violation check
        # ----------------------------
        if vehicle.is_at_traffic_light():
            tl_state = vehicle.get_traffic_light_state()  # RED, YELLOW, GREEN, UNKNOWN
            vehicle_speed = vehicle.get_velocity()
            speed_kmh = 3.6 * math.sqrt(
                vehicle_speed.x**2 + vehicle_speed.y**2 + vehicle_speed.z**2
            )
            accel = vehicle.get_acceleration()
            tf = vehicle.get_transform()
            forward = tf.get_forward_vector()
            longitudinal_accel = (
                accel.x * forward.x + accel.y * forward.y + accel.z * forward.z
            )

            if (
                tl_state == carla.TrafficLightState.Red
                and speed_kmh > TOLERANCE_KMH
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
                        speed_kmh,
                        "RED_LIGHT_VIOLATION",
                        violation_details,
                    )
                    traffic_violation_active = True
                    # hud.set_alert("RED LIGHT VIOLATION!")  # Optional: show on HUD

            elif (
                tl_state == carla.TrafficLightState.Yellow
                and speed_kmh > TOLERANCE_KMH
                and not traffic_violation_active
            ):
                logger.log(
                    phase_id,
                    "TRAFFIC_LIGHT",
                    speed_kmh,
                    "YELLOW_LIGHT_PASS",
                    f"Passed yellow at {vehicle.get_location()}",
                )
                traffic_violation_active = True
        else:
            traffic_violation_active = False

        # ----------------------------
        # Waypoint guidance
        # ----------------------------
        if waypoint_index < len(scenario_waypoints):
            target_wp = scenario_waypoints[waypoint_index]
            wp_loc = target_wp.transform.location
            dist = vehicle_loc.distance(wp_loc)

            # ---------- ARROW COMPUTATION ----------
            vehicle_tf = vehicle.get_transform()
            forward = vehicle_tf.get_forward_vector()
            vec = wp_loc - vehicle_tf.location
            vec_norm = math.sqrt(vec.x**2 + vec.y**2)
            if vec_norm > 0:
                vec.x /= vec_norm
                vec.y /= vec_norm
                dot = forward.x * vec.x + forward.y * vec.y
                det = forward.x * vec.y - forward.y * vec.x
                angle = math.atan2(det, dot)
                hud.set_arrow(angle)

            if dist < WAYPOINT_RADIUS:
                waypoint_index += 1
                reacted = False
                hud.set_arrow(None)
            else:
                dir_text, scenario_text = scenario_meta[waypoint_index]
                hud.set_direction(dir_text)
                hud.set_scenario(scenario_text)

                # Only trigger scenario if user traveled buffer distance from previous
                if (
                    waypoint_index == 1
                    and not pedestrian
                    and not scenario_triggered[waypoint_index]
                ):
                    dist_to_wp = vehicle_loc.distance(wp_loc)
                    if dist_to_wp < TRIGGER_DISTANCE:
                        ped_bp = random.choice(bp_lib.filter("walker.pedestrian.*"))
                        ped_location = carla.Location(
                            x=wp_loc.x + random.uniform(-2, 2),
                            y=wp_loc.y + random.uniform(-2, 2),
                            z=wp_loc.z,
                        )
                        ped_tf = carla.Transform(ped_location)
                        pedestrian = world.try_spawn_actor(ped_bp, ped_tf)
                        if pedestrian:
                            ped_ctrl_bp = bp_lib.find("controller.ai.walker")
                            ped_controller = world.spawn_actor(
                                ped_ctrl_bp, carla.Transform(), attach_to=pedestrian
                            )
                            ped_controller.start()
                            cross_target = carla.Location(
                                x=wp_loc.x + random.uniform(-5, 5),
                                y=wp_loc.y
                                + random.choice([-5, 5]),  # left or right side
                                z=wp_loc.z,
                            )
                            ped_controller.go_to_location(cross_target)
                            ped_controller.set_max_speed(1.2)

                            scenario_triggered[waypoint_index] = True
        else:
            hud_direction = "Route complete"
            hud_scenario = ""
            hud.set_direction(hud_direction)
            hud.set_scenario(hud_scenario)
            hud.set_arrow(None)

        # ----------------------------
        # SPEED LIMIT (RIGHT HUD)
        # ----------------------------
        # current_virtual_speed = virtual_speed_limits.get(waypoint_index, 60)
        wp = carla_map.get_waypoint(vehicle.get_location())
        speed_limit = vehicle.get_speed_limit()
        velocity = vehicle.get_velocity()
        cur_speed = 3.6 * math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)

        if cur_speed > speed_limit + TOLERANCE_KMH:
            if not speed_violation_active:
                speed_violation_active = True
                max_speed_during_violation = cur_speed
                violation_speed_limit = speed_limit
                print(violation_speed_limit)
                violation_location = vehicle.get_location()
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
            speed_violation_active = False
            max_speed_during_violation = 0.0
            violation_speed_limit = 0.0
            violation_location = None
        hud.set_speed_limit(speed_limit)
        # HUD Update
        hud.update(vehicle, control)

        # ----------------------------
        # Logging HUD cues
        # ----------------------------
        current_hud_cue = f"{hud_direction}|{hud_scenario}"
        if current_hud_cue != last_hud_cue:
            hud_cue_time = time.time()
            logger.log(phase_id, "HUD", hud.speed_kmh, "HUD_CUE", current_hud_cue)
            last_hud_cue = current_hud_cue
            reacted = False  # Reset reaction for new scenario

        # ----------------------------
        # Reaction logging
        # ----------------------------
        if (
            hud_cue_time
            and not reacted
            and hud_scenario in ["PEDESTRIAN CROSSING", "STOPLIGHT AHEAD"]
        ):
            if joystick_controller.brake_pressed():
                rt = time.time() - hud_cue_time
                logger.log(phase_id, "REACTION", hud.speed_kmh, "BRAKE_RT", rt)
                reacted = True

        elapsed = time.time() - start_time

        # Optional: could also run phase_manager logic here
        # manager.run_phase_step(phase_id)

except KeyboardInterrupt:
    print("Experiment interrupted by user.")
    print(f"Phase {phase_name} completed. Duration: {duration:.2f} seconds.")
    logger.log(phase_id, "STOP", duration, "PHASE_STOP", phase_name)

except Exception as e:
    print("FATAL ERROR:", e)
    import traceback

    traceback.print_exc()

finally:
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

    pygame.quit()
    print("Experiment completed, all actors destroyed.")
