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
settings.synchronous_mode = True
settings.fixed_delta_seconds = 0.05  # 20 FPS simulation
settings.no_rendering_mode = False
world.apply_settings(settings)

# Traffic Manager
tm = client.get_trafficmanager()
tm.set_synchronous_mode(True)
tm.set_hybrid_physics_mode(False)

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
vehicles = world.get_actors().filter("vehicle.*")
walkers = world.get_actors().filter("walker.pedestrian.*")

spawned_vehicles = []
spawned_walkers = []

spawn_points = world.get_map().get_spawn_points()
vehicle_bps = bp_lib.filter("vehicle.*")
walker_bps = bp_lib.filter("walker.pedestrian.*")
for i, sp in enumerate(spawn_points[:10]):
    bp = vehicle_bps[i % len(vehicle_bps)]
    veh = world.try_spawn_actor(bp, sp)
    if veh:
        veh.set_autopilot(True, tm.get_port())
        spawned_vehicles.append(veh)

walker_list = []
walker_controllers = []
for _ in range(5):
    loc = random.choice(spawn_points).location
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
        walker_controller.set_max_speed(1.2 + random.random())  # m/s
        walker_controllers.append(walker_controller)


# ----------------------------
# Initialize Pygame window
# ----------------------------
pygame.init()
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
    carla_map.get_waypoint(carla.Location(x=200, y=150, z=0)),  # Scenario 1: stoplight
    carla_map.get_waypoint(carla.Location(x=500, y=100, z=0)),  # Scenario 2: pedestrian
    carla_map.get_waypoint(carla.Location(x=800, y=250, z=0)),  # Scenario 3: speed zone
]
scenario_meta = [
    ("Prepare to stop", "STOPLIGHT AHEAD"),
    ("Slow down", "PEDESTRIAN CROSSING"),
    ("Reduce speed", "SPEED ZONE"),
]
virtual_speed_limits = {0: 60, 1: 60, 2: 30}

scenario_triggered = [False] * len(scenario_meta)
last_scenario_location = vehicle.get_location()

waypoint_index = 0
pedestrian = None
ped_spawned = False

tick_duration = settings.fixed_delta_seconds
next_tick_time = time.time() + tick_duration

# ----------------------------
# Main Loop for Phases
# ----------------------------
try:
    for phase_id, phase_name in [(1, "Baseline"), (2, "Assisted")]:
        print(f"Starting Phase {phase_id} ({phase_name})")
        start_time = time.time()
        elapsed = 0.0

        reacted = False
        hud_cue_time = None
        last_hud_cue = None
        hud_direction = ""
        hud_scenario = ""

        while elapsed < PHASE_TIME_LIMIT:
            world.tick()  # Tick the world
            pygame.event.pump()  # Keep pygame responsive
            control = joystick_controller.get_control()  # Apply joystick inputs
            vehicle.apply_control(control)

            vehicle_loc = vehicle.get_location()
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
                        ped_bp = random.choice(bp_lib.filter("walker.pedestrian.*"))
                        ped_tf = carla.Transform(wp_loc + carla.Location(x=2, y=0, z=0))
                        pedestrian = world.try_spawn_actor(ped_bp, ped_tf)
                        if pedestrian:
                            ped_ctrl_bp = bp_lib.find("controller.ai.walker")
                            ped_controller = world.spawn_actor(
                                ped_ctrl_bp, carla.Transform(), attach_to=pedestrian
                            )
                            ped_controller.start()
                            ped_controller.go_to_location(
                                random.choice(spawn_points).location
                            )
                            ped_controller.set_max_speed(1.2)

                scenario_triggered[waypoint_index] = True
                last_scenario_location = vehicle_loc
            else:
                hud_direction = "Route complete"
                hud_scenario = ""
                hud.set_direction(hud_direction)
                hud.set_scenario(hud_scenario)
                hud.set_arrow(None)

            # ----------------------------
            # SPEED LIMIT (RIGHT HUD)
            # ----------------------------
            current_virtual_speed = virtual_speed_limits.get(waypoint_index, 60)
            hud.set_speed_limit(current_virtual_speed)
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
            sleep_time = next_tick_time - time.time()
            if sleep_time > 0:
                time.sleep(sleep_time)
            next_tick_time += tick_duration

except KeyboardInterrupt:
    print("Experiment interrupted by user.")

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
