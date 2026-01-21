import carla
import math


STOPLIGHT_ZONE = carla.Location(x=230, y=195, z=0)
STOPLIGHT_RADIUS = 10


class StoplightScenario:
    NAME = "stoplight"

    def __init__(self, world, vehicle, logger, joystick, phase):
        self.world = world
        self.vehicle = vehicle
        self.logger = logger
        self.joystick = joystick
        self.phase = phase

    def _speed(self):
        vel = self.vehicle.get_velocity()
        return 3.6 * math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)

    def run(self, duration=30):
        start_time = self.world.get_snapshot().timestamp.elapsed_seconds
        violated = False

        while True:
            self.world.tick()
            self.joystick.apply_control()
            elapsed = self.world.get_snapshot().timestamp.elapsed_seconds - start_time
            speed = self._speed()
            vehicle_loc = self.vehicle.get_location()

            if vehicle_loc.distance(STOPLIGHT_ZONE) < STOPLIGHT_RADIUS and speed > 5:
                violated = True
                self.logger.log(self.phase, self.NAME, speed, "RED_LIGHT_VIOLATION")
                break

            if elapsed > duration:
                break

        if not violated:
            self.logger.log(
                self.phase, self.NAME, self._speed(), "STOPPED_SUCCESSFULLY"
            )
