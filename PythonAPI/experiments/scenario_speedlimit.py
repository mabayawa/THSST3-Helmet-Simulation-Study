import carla
import math


SPEED_LIMIT_ZONE = carla.Location(x=400, y=200, z=0)
SPEED_LIMIT_RADIUS = 30


class SpeedLimitScenario:
    NAME = "speed_limit_change"


    def __init__(self, world, vehicle, logger, joystick, phase):
        self.world = world
        self.vehicle = vehicle
        self.logger = logger
        self.joystick = joystick
        self.phase = phase
        self.major_limit = 60
        self.minor_limit = 30


    def _speed(self):
        v = self.vehicle.get_velocity()
        return 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)


    def run(self, duration=30):
        start = self.world.get_snapshot().timestamp.elapsed_seconds
        in_minor = False


        while True:
            self.world.tick()
            self.joystick.apply_control()
            elapsed = self.world.get_snapshot().timestamp.elapsed_seconds - start
            speed = self._speed()
            vehicle_loc = self.vehicle.get_location()


            if vehicle_loc.distance(SPEED_LIMIT_ZONE) < SPEED_LIMIT_RADIUS:
                in_minor = True


            current_limit = self.minor_limit if in_minor else self.major_limit


            if speed > current_limit:
                self.logger.log(self.phase, self.NAME, speed, "OVERSPEED")


            if elapsed > duration:
                self.logger.log(self.phase, self.NAME, speed, "SCENARIO_END")
                break