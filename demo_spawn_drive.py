import carla
import random
import time

HOST = "host.docker.internal"
PORT = 2000


def main():
    client = carla.Client(HOST, PORT)
    client.set_timeout(30.0)

    world = client.get_world()
    blueprint_library = world.get_blueprint_library()
    spectator = world.get_spectator()

    vehicle_bp = blueprint_library.filter("vehicle.tesla.model3")[0]
    spawn_point = random.choice(world.get_map().get_spawn_points())

    vehicle = world.spawn_actor(vehicle_bp, spawn_point)
    print(f"Vehicle spawned id={vehicle.id}")

    try:
        for _ in range(300):
            transform = vehicle.get_transform()

            # Camera just behind and above the vehicle
            spectator.set_transform(
                carla.Transform(
                    transform.location
                    + transform.get_forward_vector() * -6
                    + carla.Location(z=3),
                    transform.rotation,
                )
            )

            vehicle.apply_control(carla.VehicleControl(throttle=0.5))
            time.sleep(0.05)

    finally:
        vehicle.destroy()
        print("Vehicle destroyed")


if __name__ == "__main__":
    main()
