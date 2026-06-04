#!/usr/bin/env python3
"""Measure a vehicle's throttle and brake response and write Autoware-style lookup maps.

Every trial spawns the car fresh, accelerates it at full throttle (lane-keeping on CARLA's
own waypoints) to the test speed, then gives one throttle or brake value for 0.6 s and
records the mean acceleration over the last 0.4 s. If a brake stops the car before the
end, the result is the average deceleration from the command to the stop (start speed /
time to stop): at low speed the Prius locks up from brake 0.25, and that is real, not
noise. Brake trials run three times and keep the median, which removes one-off lock-ups.
A trial that misses its speed is filled from the nearest speed, never written as a
measurement. The result is two CSV tables in the format of Autoware's
raw_vehicle_cmd_converter (first row: speeds, first column: command):

  accel_map.csv  throttle (0..1) x speed -> acceleration [m/s^2]
  brake_map.csv  brake    (0..1) x speed -> acceleration [m/s^2] (negative)

The controller inverts them: for a wanted acceleration at the current speed it picks the
throttle, or the brake when even zero throttle accelerates too much.

Usage: longitudinal_map.py BLUEPRINT OUT_DIR   (CARLA running, nothing else ticking it)
"""
import csv
import math
import os
import sys

import carla

BLUEPRINT = sys.argv[1] if len(sys.argv) > 1 else "vehicle.toyota.prius"
OUT_DIR = sys.argv[2] if len(sys.argv) > 2 else "."
DT = 0.05
SPEEDS = [0.0, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0]
THROTTLES = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0]
BRAKES = [0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.75, 1.0]
SPAWN_INDEX = 10    # Town01 spawn point with a long straight ahead
TEST_S = 0.6        # apply the command this long
BRAKE_REPEATS = 3   # brake trials per cell; the median is kept
MEASURE_S = 0.4     # average the acceleration over the end of the test


class Driver:
    def __init__(self, world, car):
        self.world, self.car, self.map = world, car, world.get_map()
        self.t = 0.0

    def steer(self):
        tf = self.car.get_transform()
        wp = self.map.get_waypoint(tf.location, project_to_road=True)
        ahead = wp.next(6.0)
        target = ahead[0].transform.location if ahead else wp.transform.location
        yaw = math.radians(tf.rotation.yaw)
        dx, dy = target.x - tf.location.x, target.y - tf.location.y
        err = math.atan2(dy, dx) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        return max(-1.0, min(1.0, 1.2 * err))

    def speed(self):
        return self.car.get_velocity().length()

    def step(self, throttle=0.0, brake=0.0):
        self.car.apply_control(carla.VehicleControl(
            throttle=throttle, brake=brake, steer=self.steer()))
        self.world.tick()
        self.t += DT
        return self.speed()

    def test(self, throttle, brake):
        v_start = self.speed()
        vs = []
        for _ in range(int(TEST_S / DT)):
            vs.append(self.step(throttle, brake))
        stopped = next((k for k, v in enumerate(vs) if v < 0.05), None)
        if brake > 0.0 and stopped is not None:
            return -v_start / ((stopped + 1) * DT)
        n = int(MEASURE_S / DT)
        window = vs[-n:]
        return (window[-1] - window[0]) / ((len(window) - 1) * DT)


def trial(world, bp, spawn, v_target, throttle, brake):
    """Fresh car, full-throttle run-up to v_target, one command. None if speed missed."""
    car = world.try_spawn_actor(bp, spawn)
    if car is None:
        return None
    try:
        for _ in range(40):
            world.tick()
        drv = Driver(world, car)
        for _ in range(int(20.0 / DT)):
            if drv.speed() >= v_target - 0.1:
                break
            drv.step(1.0, 0.0)
        v0 = drv.speed()
        if abs(v0 - v_target) > 0.6:
            return None
        return drv.test(throttle, brake)
    finally:
        car.destroy()
        world.tick()


def fill_missing(table, cmds, speeds):
    """Fill rejected cells from the nearest measured speed of the same command."""
    for c in cmds:
        for i, v in enumerate(speeds):
            if table[(c, v)] is not None:
                continue
            for d in range(1, len(speeds)):
                for j in (i - d, i + d):
                    if 0 <= j < len(speeds) and table[(c, speeds[j])] is not None:
                        table[(c, v)] = table[(c, speeds[j])]
                        break
                if table[(c, v)] is not None:
                    break


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)
    try:
        bp = world.get_blueprint_library().find(BLUEPRINT)
        # A spawn point on a long straight, so the run-up to 12 m/s stays on it.
        spawn = world.get_map().get_spawn_points()[SPAWN_INDEX]
        fmt = lambda x: "  n/a" if x is None else f"{x:+.2f}"  # noqa: E731

        accel = {}
        brake = {}
        for v in SPEEDS:
            for th in THROTTLES:
                accel[(th, v)] = trial(world, bp, spawn, v, th, 0.0)
            for br in BRAKES:
                # Braking from standstill measures nothing; use 1 m/s as the slowest speed.
                runs = [trial(world, bp, spawn, max(v, 1.0), 0.0, br)
                        for _ in range(BRAKE_REPEATS)]
                runs = sorted(min(0.0, a) for a in runs if a is not None)
                brake[(br, v)] = runs[len(runs) // 2] if runs else None
            print(f"v={v:4.1f}  accel " + " ".join(fmt(accel[(t, v)]) for t in THROTTLES) +
                  " | brake " + " ".join(fmt(brake[(b, v)]) for b in BRAKES), flush=True)
        fill_missing(accel, THROTTLES, SPEEDS)
        fill_missing(brake, BRAKES, SPEEDS)

        os.makedirs(OUT_DIR, exist_ok=True)
        for name, cmds, table in (("accel_map.csv", THROTTLES, accel),
                                  ("brake_map.csv", BRAKES, brake)):
            with open(os.path.join(OUT_DIR, name), "w", newline="") as f:
                wr = csv.writer(f)
                wr.writerow(["default"] + [f"{v:g}" for v in SPEEDS])
                for c in cmds:
                    wr.writerow([f"{c:g}"] + [f"{table[(c, v)]:.3f}" for v in SPEEDS])
        print(f"wrote {OUT_DIR}/accel_map.csv and brake_map.csv")
    finally:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)


if __name__ == "__main__":
    main()
