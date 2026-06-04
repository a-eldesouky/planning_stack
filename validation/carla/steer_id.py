#!/usr/bin/env python3
"""Measure the steering angle CARLA produces per unit of normalized steer.

The controller converts its road-wheel angle to CARLA's [-1, 1] steer by dividing by
vehicle.max_front_steer, so that parameter must be the angle steer = 1.0 gives. This
drives the car at about 2.5 m/s with constant steer, reads the yaw rate and converts it
to the equivalent bicycle-model angle: delta = atan(wheelbase * yaw_rate / v).

Usage: steer_id.py [blueprint] [wheelbase]   (CARLA running, no bridge ticking it)
"""
import math
import sys

import carla

BLUEPRINT = sys.argv[1] if len(sys.argv) > 1 else "vehicle.toyota.prius"
WHEELBASE = float(sys.argv[2]) if len(sys.argv) > 2 else 2.819
SPEED = 3.0


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    if not world.get_map().name.endswith("Town01"):
        world = client.load_world("Town01")
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    # A long straight in Town01 with room on both sides for a short constant-steer run.
    start = world.get_map().get_waypoint(carla.Location(x=101.4, y=133.4)).transform
    start.location.z += 0.3
    car = world.spawn_actor(world.get_blueprint_library().find(BLUEPRINT), start)

    def speed():
        v = car.get_velocity()
        return math.hypot(v.x, v.y)

    def run(steer):
        car.set_transform(start)
        car.set_target_velocity(carla.Vector3D())
        for _ in range(20):
            car.apply_control(carla.VehicleControl(brake=1.0))
            world.tick()
        for _ in range(200):
            if speed() >= SPEED:
                break
            car.apply_control(carla.VehicleControl(throttle=0.5))
            world.tick()
        rates, speeds = [], []
        for k in range(60):
            car.apply_control(carla.VehicleControl(throttle=0.3 if speed() < SPEED else 0.0,
                                                   steer=steer))
            world.tick()
            if k > 30:  # skip the transient
                rates.append(math.radians(car.get_angular_velocity().z))
                speeds.append(speed())
        yaw_rate = sum(rates) / len(rates)
        v = sum(speeds) / len(speeds)
        return math.degrees(math.atan(WHEELBASE * yaw_rate / v)), v

    try:
        for steer in [0.05, 0.1, 0.2, 0.3, -0.1, -0.2, -0.3]:
            delta, v = run(steer)
            print(f"steer={steer:+.2f}  v={v:.2f} m/s  angle={delta:+.2f} deg  "
                  f"gain={delta / steer:.1f} deg per unit")
    finally:
        car.destroy()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)


if __name__ == "__main__":
    main()
