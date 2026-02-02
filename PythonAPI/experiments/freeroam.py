#!/usr/bin/env python
import sys
import os

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

import carla
import pygame
import time
import math
from joystick_controller import JoystickController
from hud import HUD

# ----------------------------
# CARLA setup
# ----------------------------
CARLA_HOST = "localhost"
CARLA_PORT = 2000
WINDOW_WIDTH = 3440
WINDOW_HEIGHT = 1440
MAP_NAME = "Town03"

client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(10.0)

# Load the correct map
print(f"Loading map: {MAP_NAME}")
client.load_world(MAP_NAME)
world = client.get_world()
for _ in range(50):
    world.tick()
bp_lib = world.get_blueprint_library()

# ----------------------------
# Spawn motorcycle
# ----------------------------
vehicle_bp = bp_lib.find("vehicle.tesla.model3")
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

vehicle.set_simulate_physics(True)
vehicle.apply_control(carla.VehicleControl(throttle=0.001))

# ----------------------------
# Pygame window and HUD
# ----------------------------
pygame.init()
display = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
hud = HUD(WINDOW_WIDTH, WINDOW_HEIGHT)
pygame.display.set_caption("CARLA Free Roam")

# Attach camera
left_mirror_surface = None
right_mirror_surface = None
rear_mirror_surface = None
SIDE_MIRROR_W = 360
SIDE_MIRROR_H = 240
REAR_MIRROR_W = 600
REAR_MIRROR_H = 200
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
    carla.Location(x=0.6, y=-1.05, z=1.35), carla.Rotation(yaw=160)
)
left_mirror_cam = world.spawn_actor(mirror_bp, left_mirror_tf, attach_to=vehicle)

right_mirror_tf = carla.Transform(
    carla.Location(x=0.6, y=1.05, z=1.35), carla.Rotation(yaw=160)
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


def display_image(image, display_surface):
    import numpy as np
    import pygame.surfarray as surfarray

    arr = np.frombuffer(image.raw_data, dtype=np.uint8)
    arr = arr.reshape((image.height, image.width, 4))
    arr = arr[:, :, :3][:, :, ::-1]
    surf = surfarray.make_surface(arr.swapaxes(0, 1))
    display_surface.blit(surf, (0, 0))
    hud.draw(display_surface)
    # Get vehicle location and display it on the screen
    vehicle_location = vehicle.get_location()
    coord_text = f"X: {vehicle_location.x:.2f}, Y: {vehicle_location.y:.2f}, Z: {vehicle_location.z:.2f}"
    font = pygame.font.SysFont("Arial", 30)
    text = font.render(coord_text, True, (255, 255, 255))
    display_surface.blit(text, (10, 10))  # Display coordinates at top-left corner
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
# ----------------------------
# Joystick
# ----------------------------
joystick_controller = JoystickController(vehicle)

# ----------------------------
# Free roam loop
# ----------------------------
try:
    print("You can freely drive now. Press Ctrl+C to exit.")
    while True:
        world.tick()
        pygame.event.pump()
        control = joystick_controller.get_control()
        vehicle.apply_control(control)
        hud.update(vehicle, control)

except KeyboardInterrupt:
    print("Exiting free roam.")

finally:
    if camera:
        camera.stop()
        camera.destroy()
    if vehicle:
        vehicle.destroy()
    for cam in [left_mirror_cam, right_mirror_cam, rear_mirror_cam]:
        if cam:
            cam.stop()
            cam.destroy()
    pygame.quit()
    print("Freeroam session ended.")
