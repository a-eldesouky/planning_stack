#!/usr/bin/env python3
"""Load Town01 in asynchronous mode and remove every vehicle, sensor and walker."""
import carla

client = carla.Client("localhost", 2000)
client.set_timeout(60.0)
world = client.get_world()
if not world.get_map().name.endswith("Town01"):
    world = client.load_world("Town01")
settings = world.get_settings()
settings.synchronous_mode = False
settings.fixed_delta_seconds = None
world.apply_settings(settings)
actors = [a for a in world.get_actors()
          if a.type_id.startswith(("vehicle.", "sensor.", "walker."))]
client.apply_batch_sync([carla.command.DestroyActor(a) for a in actors])
print(f"{world.get_map().name}: removed {len(actors)} actors")
