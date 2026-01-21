from scenario_stoplight import StoplightScenario
from scenario_pedestrian import PedestrianScenario
from scenario_speedlimit import SpeedLimitScenario


class PhaseManager:
    def __init__(self, world, vehicle, joystick, logger):
        self.world = world
        self.vehicle = vehicle
        self.logger = logger
        self.joystick = joystick

    def run_phase(self, phase_id, time_limit):
        scenarios = [
            StoplightScenario(
                self.world, self.vehicle, self.logger, self.joystick, phase_id
            ),
            PedestrianScenario(
                self.world, self.vehicle, self.logger, self.joystick, phase_id
            ),
            SpeedLimitScenario(
                self.world, self.vehicle, self.logger, self.joystick, phase_id
            ),
        ]

        for scenario in scenarios:
            scenario.run(duration=time_limit)
