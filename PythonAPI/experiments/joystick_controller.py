import pygame
import carla
from configparser import ConfigParser
import math


class JoystickController:
    def __init__(self, vehicle, config_path="wheel_config.ini"):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected!")
        self.vehicle = vehicle
        self.joystick = pygame.joystick.Joystick(0)
        self.joystick.init()
        print("Joystick initialized:", self.joystick.get_name())

        # ---- LOAD CONFIG ----
        # Load mapping
        self.parser = ConfigParser()
        self.parser.read(config_path)
        self.steer_idx = int(self.parser.get("G29 Racing Wheel", "steering_wheel"))
        self.throttle_idx = int(self.parser.get("G29 Racing Wheel", "throttle"))
        self.brake_idx = int(self.parser.get("G29 Racing Wheel", "brake"))
        self.handbrake_idx = int(self.parser.get("G29 Racing Wheel", "handbrake"))
        self.reverse_idx = int(self.parser.get("G29 Racing Wheel", "reverse"))

        # Toggle state
        self.handbrake_toggle = False
        self.reverse_toggle = False

        self.steer_cache = 0.0
        # Cache last axes/buttons state
        self.axes = [0.0] * self.joystick.get_numaxes()
        self.buttons = [0] * self.joystick.get_numbuttons()
        self.prev_buttons = [0] * self.joystick.get_numbuttons()

    def update_inputs(self):
        """Update cached axes and buttons"""
        pygame.event.pump()
        self.axes = [
            self.joystick.get_axis(i) for i in range(self.joystick.get_numaxes())
        ]
        self.buttons = [
            self.joystick.get_button(i) for i in range(self.joystick.get_numbuttons())
        ]

    def get_control(self):
        """Returns a carla.VehicleControl object based on current wheel input"""
        control = carla.VehicleControl()

        # Axes (event pump is handled once per frame by the main loop)
        axes = [self.joystick.get_axis(i) for i in range(self.joystick.get_numaxes())]
        buttons = [
            self.joystick.get_button(i) for i in range(self.joystick.get_numbuttons())
        ]

        # Steering (nonlinear mapping from manual_control_steeringwheel)
        K1 = 1.0
        control.steer = K1 * math.tan(1.1 * axes[self.steer_idx])

        # Throttle
        K2 = 1.6
        throttle_cmd = (
            K2 + (2.05 * math.log10(-0.7 * axes[self.throttle_idx] + 1.4) - 1.2) / 0.92
        )
        control.throttle = min(max(throttle_cmd, 0), 1)

        # Brake
        brake_cmd = (
            1.6 + (2.05 * math.log10(-0.7 * axes[self.brake_idx] + 1.4) - 1.2) / 0.92
        )
        control.brake = min(max(brake_cmd, 0), 1)

        if buttons[self.handbrake_idx] and not self.prev_buttons[self.handbrake_idx]:
            self.handbrake_toggle = not self.handbrake_toggle
        control.hand_brake = self.handbrake_toggle

        # Reverse toggle
        if buttons[self.reverse_idx] and not self.prev_buttons[self.reverse_idx]:
            self.reverse_toggle = not self.reverse_toggle
        control.reverse = self.reverse_toggle

        # Update previous button state
        self.prev_buttons = buttons.copy()

        return control

    # ----------------------------
    # Helper functions for experiment checks
    # ----------------------------
    def brake_pressed(self, threshold=0.1):
        """Return True if brake pedal is pressed beyond threshold"""
        self.update_inputs()
        # axes range: -1 (not pressed) to +1 (fully pressed)
        return self.axes[self.brake_idx] > threshold

    def throttle_pressed(self, threshold=0.1):
        self.update_inputs()
        return self.axes[self.throttle_idx] > threshold

    def handbrake_pressed(self):
        self.update_inputs()
        return bool(self.buttons[self.handbrake_idx])
