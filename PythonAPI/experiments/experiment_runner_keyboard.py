import sys
import os
import time
import pygame
import carla

from logger import ExperimentLogger
from keyboard_controller import KeyboardController
from phase_manager import PhaseManager
from hud import HUD

# ==============================
# CONFIG
# ==============================
CARLA_HOST = "localhost"
CARLA_PORT = 2000
PHASE_TIME_LIMIT = 180
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720

# ==============================
# CARLA SETUP
# ==============================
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

# ==============================
# PYGAME + HUD
# ==============================
pygame.init()
display = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
pygame.display.set_caption("CARLA Experiment (Keyboard)")
hud = HUD(WINDOW_WIDTH, WINDOW_HEIGHT)

# Camera
camera_bp = bp_lib.find("sensor.camera.rgb")
camera_bp.set_attribute("image_size_x", str(WINDOW_WIDTH))
camera_bp.set_attribute("image_size_y", str(WINDOW_HEIGHT))
camera_bp.set_attribute("fov", "110")

camera = world.spawn_actor(
    camera_bp,
    carla.Transform(carla.Location(x=1.5, z=2.4)),
    attach_to=vehicle
)

def display_image(image):
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(image.raw_data, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    arr = arr[:, :, :3][:, :, ::-1]
    surf = surfarray.make_surface(arr.swapaxes(0, 1))
    display.blit(surf, (0, 0))
    hud.draw(display)
    pygame.display.flip()

camera.listen(display_image)

# ==============================
# LOGGER
# ==============================
logger = ExperimentLogger()

# ==============================
# KEYBOARD CONTROL STATE
# ==============================
keyboard = KeyboardController(vehicle)
# ==============================
# EXPERIMENT LOOP
# ==============================
try:
    for phase_id, phase_name in [(1, "Baseline"), (2, "Assisted")]:
        print(f"Starting Phase {phase_id} ({phase_name})")

        start_time = time.time()
        reacted = False
        hud_cue_time = None
        last_hud_cue = None

        while time.time() - start_time < PHASE_TIME_LIMIT:
            world.tick()
            pygame.event.pump()

            inputs = keyboard.parse_events()
            brake_pressed = inputs["brake"]
            hud.update(vehicle)

            vehicle_loc = vehicle.get_location()
            hud_direction = "FOLLOW THE ROAD"
            hud_scenario = ""

            # ==============================
            # SPATIAL SCENARIOS
            # ==============================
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

            # ==============================
            # HUD CUE LOGGING
            # ==============================
            current_hud_cue = f"{hud_direction}|{hud_scenario}"

            if current_hud_cue != last_hud_cue:
                hud_cue_time = time.time()
                reacted = False
                logger.log(
                    phase_id,
                    "HUD",
                    hud.speed_kmh,
                    "HUD_CUE",
                    current_hud_cue
                )
                last_hud_cue = current_hud_cue

            # ==============================
            # REACTION TIME
            # ==============================
            if hud_cue_time and not reacted and brake_pressed:
                rt = (time.time() - hud_cue_time) * 1000  # ms
                logger.log(
                    phase_id,
                    "REACTION",
                    hud.speed_kmh,
                    "BRAKE_RT_MS",
                    round(rt, 2)
                )
                reacted = True

except KeyboardInterrupt:
    print("Experiment interrupted.")

finally:
    logger.close()
    camera.stop()
    camera.destroy()
    vehicle.destroy()
    pygame.quit()
    print("Experiment completed cleanly.")
