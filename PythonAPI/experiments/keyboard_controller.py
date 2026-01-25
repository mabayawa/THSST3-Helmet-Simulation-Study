import pygame
import carla
import time

class KeyboardController:
    def __init__(self, vehicle):
        self.vehicle = vehicle
        self.control = carla.VehicleControl()
        self.reverse = False
        self.autopilot = False
        self.constant_velocity = False
        self.last_toggle_time = 0

    def _cooldown(self, delay=0.2):
        now = time.time()
        if now - self.last_toggle_time > delay:
            self.last_toggle_time = now
            return True
        return False

    def parse_events(self):
        keys = pygame.key.get_pressed()

        # -----------------------
        # Driving
        # -----------------------
        self.control.throttle = 1.0 if keys[pygame.K_w] else 0.0
        self.control.brake = 1.0 if keys[pygame.K_s] else 0.0

        if keys[pygame.K_a]:
            self.control.steer = -0.5
        elif keys[pygame.K_d]:
            self.control.steer = 0.5
        else:
            self.control.steer = 0.0

        self.control.hand_brake = keys[pygame.K_SPACE]

        # -----------------------
        # Reverse
        # -----------------------
        if keys[pygame.K_q] and self._cooldown():
            self.reverse = not self.reverse

        self.control.reverse = self.reverse

        # -----------------------
        # Autopilot
        # -----------------------
        if keys[pygame.K_p] and self._cooldown():
            self.autopilot = not self.autopilot
            self.vehicle.set_autopilot(self.autopilot)

        # -----------------------
        # Constant Velocity (CTRL+W)
        # -----------------------
        if keys[pygame.K_w] and keys[pygame.K_LCTRL] and self._cooldown():
            self.constant_velocity = not self.constant_velocity
            if self.constant_velocity:
                self.vehicle.enable_constant_velocity(carla.Vector3D(16.7, 0, 0))  # 60 km/h
            else:
                self.vehicle.disable_constant_velocity()

        self.vehicle.apply_control(self.control)

        return {
            "brake": keys[pygame.K_s],
            "throttle": keys[pygame.K_w],
            "steer": self.control.steer,
        }
