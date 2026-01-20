import carla
import math


PEDESTRIAN_ZONE = carla.Location(x=300, y=150, z=0)
PEDESTRIAN_RADIUS = 10


class PedestrianScenario:
    NAME = "pedestrian"


    def __init__(self, world, vehicle, logger, joystick, phase):
        self.world = world
        self.vehicle = vehicle
        self.logger = logger
        self.joystick = joystick
        self.phase = phase


    def _speed(self):
        v = self.vehicle.get_velocity()
        return 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)


    def run(self, duration=30):
        bp_lib = self.world.get_blueprint_library()
        ped_bp = bp_lib.filter('walker.pedestrian.*')[0]


        spawn_point = carla.Transform(PEDESTRIAN_ZONE)
        pedestrian = self.world.try_spawn_actor(ped_bp, spawn_point)
        if pedestrian is None:
            print("Failed to spawn pedestrian")
            return


        start = self.world.get_snapshot().timestamp.elapsed_seconds
        triggered = False


        while True:
            self.world.tick()
            self.joystick.apply_control()
            elapsed = self.world.get_snapshot().timestamp.elapsed_seconds - start
            speed = self._speed()
            vehicle_loc = self.vehicle.get_location()


            if not triggered and vehicle_loc.distance(PEDESTRIAN_ZONE) < PEDESTRIAN_RADIUS:
                pedestrian.apply_control(carla.WalkerControl(speed=1.4, direction=spawn_point.get_forward_vector()))
                triggered = True
                self.logger.log(self.phase, self.NAME, speed, "PEDESTRIAN_APPEARED")


            if triggered and speed < 5:
                self.logger.log(self.phase, self.NAME, speed, "YIELDED_TO_PEDESTRIAN")
                break


            if elapsed > duration:
                self.logger.log(self.phase, self.NAME, speed, "TIMEOUT")
                break


        pedestrian.destroy()