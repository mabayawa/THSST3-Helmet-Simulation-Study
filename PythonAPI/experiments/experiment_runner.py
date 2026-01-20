import carla
import time
from logger import ExperimentLogger
from phase_manager import PhaseManager
from joystick_controller import JoystickController


CARLA_HOST = 'localhost'
CARLA_PORT = 2000
PHASE_TIME_LIMIT = 180


client = carla.Client(CARLA_HOST, CARLA_PORT)
client.set_timeout(10.0)
world = client.get_world()
bp_lib = world.get_blueprint_library()


# Spawn motorcycle
vehicle_bp = bp_lib.find('vehicle.kawasaki.ninja') if 'vehicle.kawasaki.ninja' in [bp.id for bp in bp_lib] else bp_lib.filter('vehicle.*')[0]
spawn_point = world.get_map().get_spawn_points()[0]
vehicle = world.spawn_actor(vehicle_bp, spawn_point)


# Initialize joystick and logger
joystick_controller = JoystickController(vehicle)
logger = ExperimentLogger()
manager = PhaseManager(world, vehicle, joystick_controller, logger)


# Run phases
print("Starting Phase 1 (Baseline)")
manager.run_phase(phase_id=1, time_limit=PHASE_TIME_LIMIT)
time.sleep(5)
print("Starting Phase 2 (Assisted)")
manager.run_phase(phase_id=2, time_limit=PHASE_TIME_LIMIT)


logger.close()
vehicle.destroy()
print("Experiment completed")