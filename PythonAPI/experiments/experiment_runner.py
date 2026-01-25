import sys
import os

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import carla
import pygame
import time
import math
from logger import ExperimentLogger
from phase_manager import PhaseManager
from joystick_controller import JoystickController
from hud import HUD


CARLA_HOST = "localhost"
CARLA_PORT = 2000
PHASE_TIME_LIMIT = 180
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720


client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(10.0)
world = client.get_world()
bp_lib = world.get_blueprint_library()


# Spawn motorcycle
vehicle_bp = (
    bp_lib.find("vehicle.kawasaki.ninja")
    if "vehicle.kawasaki.ninja" in [bp.id for bp in bp_lib]
    else bp_lib.filter("vehicle.*")[0]
)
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
joystick_controller = JoystickController(vehicle)
logger = ExperimentLogger()
manager = PhaseManager(world, vehicle, joystick_controller, logger)

# ----------------------------
# Main Loop for Phases
# ----------------------------
try:
    for phase_id, phase_name in [(1, "Baseline"), (2, "Assisted")]:
        print(f"Starting Phase {phase_id} ({phase_name})")
        start_time = time.time()
        elapsed = 0.0
        while elapsed < PHASE_TIME_LIMIT:
            world.tick()  # Tick the world
            pygame.event.pump()  # Keep pygame responsive
            joystick_controller.apply_control()  # Apply joystick inputs

            # ----------------------------
            # Update HUD data
            # ----------------------------
            hud.update(vehicle)

            vehicle_loc = vehicle.get_location()
            hud_direction = "FOLLOW THE ROAD"
            hud_scenario = ""
            
            # ----------------------------
            # Navigation guidance (spatial)
            # ----------------------------
            stoplight_loc = carla.Location(x=230, y=195, z=0)
            ped_loc = carla.Location(x=300, y=150, z=0)
            speed_zone = carla.Location(x=400, y=200, z=0)

            if vehicle_loc.distance(stoplight_loc) < 40:
                hud_direction = "PREPARE TO STOP"
                hud_scenario = "STOPLIGHT AHEAD"

            elif vehicle_loc.distance(ped_loc) < 40:
                hud_direction = "SLOW DOWN"
                hud_scenario = "PEDESTRIAN CROSSING"

            elif vehicle_loc.distance(speed_zone) < 50:
                hud_direction = "REDUCE SPEED"
                hud_scenario = "30 KM/H ZONE"

            hud.set_direction(hud_direction)
            hud.set_scenario(hud_scenario)

            # ----------------------------
            # HUD logging (only on change)
            # ----------------------------
            current_hud_cue = f"{hud_direction}|{hud_scenario}"

            if current_hud_cue != last_hud_cue:
                hud_cue_time = time.time()
                logger.log(
                    phase_id,
                    "HUD",
                    hud.speed_kmh,
                    "HUD_CUE",
                    current_hud_cue
                )
                last_hud_cue = current_hud_cue

            if hud_cue_time and not reacted:
                if joystick_controller.brake_pressed():
                    rt = time.time() - hud_cue_time
                    logger.log(phase_id, "REACTION", hud.speed_kmh, "BRAKE_RT", rt)
                    reacted = True
        
            elapsed = time.time() - start_time

            # Optional: could also run phase_manager logic here
            # manager.run_phase_step(phase_id)

except KeyboardInterrupt:
    print("Experiment interrupted by user.")

finally:
    logger.close()
    if camera is not None:
        camera.stop()
        camera.destroy()
    if vehicle is not None:
        vehicle.destroy()
    pygame.quit()
    print("Experiment completed, all actors destroyed.")
