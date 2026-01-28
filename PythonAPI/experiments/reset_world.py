import carla
import sys

CARLA_HOST = "localhost"
CARLA_PORT = 2000


def reset_world():
    try:
        client = carla.Client(CARLA_HOST, CARLA_PORT)
        client.set_timeout(10.0)
        MAP_NAME = "Town03"
        # Get current world
        world = client.get_world()
        print(f"Resetting current map: {MAP_NAME}")

        # Reload the same map to reset
        client.load_world(MAP_NAME)
        print("World reset complete.")

    except Exception as e:
        print("Error resetting world:", e)
        sys.exit(1)


if __name__ == "__main__":
    reset_world()
