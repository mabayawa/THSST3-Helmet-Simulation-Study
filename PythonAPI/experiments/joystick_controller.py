import pygame
import carla


class JoystickController:
    def __init__(self, vehicle):
        pygame.init()
        pygame.joystick.init()
        self.vehicle = vehicle
        self.joystick = pygame.joystick.Joystick(0)
        self.joystick.init()
        print("Joystick initialized:", self.joystick.get_name())


def apply_control(self):
    pygame.event.pump()
    steer = self.joystick.get_axis(0)
    throttle = (1 - self.joystick.get_axis(1)) / 2
    brake = (1 - self.joystick.get_axis(2)) / 2
    control = carla.VehicleControl(
        throttle=throttle,
        steer=steer,
        brake=brake
    )
    self.vehicle.apply_control(control)