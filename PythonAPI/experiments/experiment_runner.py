import sys
import os

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import carla
import pygame
import time
from logger import ExperimentLogger
from phase_manager import PhaseManager
from joystick_controller import JoystickController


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
    array = image.raw_data
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(array, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    # Convert BGRA to RGB
    arr = arr[:, :, :3][:, :, ::-1]
    surf = pygame.surfarray.make_surface(arr.swapaxes(0, 1))
    display_surface.blit(surf, (0, 0))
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
