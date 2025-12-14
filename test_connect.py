import carla

client = carla.Client("host.docker.internal", 2000)
client.set_timeout(30.0)

world = client.get_world()
print(world.get_map().name)