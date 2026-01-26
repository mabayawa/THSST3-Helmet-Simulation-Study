# g29_controller.py
import carla
import math
import pygame
import os
import ctypes

dll_path = os.path.join(os.path.dirname(__file__), "hidapi.dll")
ctypes.WinDLL(dll_path)
import hid
from g29py import G29  # from the official wheel driver (g29py)


class JoystickController:
    def __init__(self, vehicle):
        pygame.init()

        # G29 Python driver
        self.g29 = G29()
        self.g29.listen()  # start listening in a thread

        self.vehicle = vehicle

        # Toggles
        self.handbrake_toggle = False
        self.reverse_toggle = False

        # Last button states
        self.last_buttons = {}

        # Map button names you care about
        # (these names come from g29py’s get_state button keys)
        self.button_map = {
            "up": "up",
            "down": "down",
            "left": "left",
            "right": "right",
            "X": "X",
            "O": "O",
            "triangle": "S",  # if needed
            "square": "T",  # if needed
            # Add/rename based on actual g29py output
        }

    def get_control(self):
        """Returns a carla.VehicleControl using g29py inputs."""
        state = self.g29.get_state()

        control = carla.VehicleControl()

        # ------------------------------------------------
        # Steering — g29py returns float steering [-1, 1]
        # ------------------------------------------------
        steer = state.get("steering", 0.0)  # -1 (left) to 1 (right)
        # You can apply custom curve if wanted
        control.steer = steer

        # ------------------------------------------------
        # Throttle & Brake — pedals range [-1, 1] by g29py
        # transform to [0, 1]
        # ------------------------------------------------
        raw_gas = state.get("accelerator", 0.0)
        raw_brake = state.get("brake", 0.0)

        # g29py defines -1 as not pressed, 1 as fully pressed
        control.throttle = max(0.0, (raw_gas + 1) / 2.0)
        control.brake = max(0.0, (raw_brake + 1) / 2.0)

        # --------------------------------------------
        # Button toggles for handbrake and reverse
        # --------------------------------------------
        # g29py.get_state() produces a dict like:
        # {"up":0,"down":0,"left":0,...,"R2":0,...}
        buttons = state

        # Handbrake toggle example: use button "R2"
        if buttons.get("R2", 0) and not self.last_buttons.get("R2", 0):
            self.handbrake_toggle = not self.handbrake_toggle

        control.hand_brake = self.handbrake_toggle

        # Reverse toggle example: use button "L2"
        if buttons.get("L2", 0) and not self.last_buttons.get("L2", 0):
            self.reverse_toggle = not self.reverse_toggle

        control.reverse = self.reverse_toggle

        # Save last state for edge detection
        self.last_buttons = buttons.copy()

        return control

    # ----------------------------
    # Helper functions for experiment logic
    # ----------------------------

    def brake_pressed(self, threshold=0.2):
        """Return True if brake pedal is pressed past threshold."""
        state = self.g29.get_state()
        raw_brake = state.get("brake", 0.0)
        value = max(0.0, (raw_brake + 1) / 2.0)
        return value > threshold

    def throttle_pressed(self, threshold=0.2):
        state = self.g29.get_state()
        raw_gas = state.get("accelerator", 0.0)
        value = max(0.0, (raw_gas + 1) / 2.0)
        return value > threshold

    def handbrake_pressed(self):
        return self.handbrake_toggle

    def reverse_pressed(self):
        return self.reverse_toggle

    # ----------------------------
    # Optional force feedback examples
    # ----------------------------
    def set_ffb_constant(self, strength=0.5):
        """
        Example: set a constant force feedback effect.
        Optional parameters depend on what g29py supports.
        """
        # range/values can be set using g29py API
        try:
            self.g29.force_constant(val=strength)
        except Exception as e:
            print("FFB constant not applied:", e)

    def set_frict(self, strength=0.5):
        try:
            self.g29.set_friction(strength)
        except Exception as e:
            print("FFB friction not applied:", e)
