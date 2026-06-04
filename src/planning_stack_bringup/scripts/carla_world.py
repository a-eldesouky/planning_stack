#!/usr/bin/env python3
"""Prepare and drive the CARLA world for the planning stack.

  carla_world.py load [--town Town01]   load the town (asynchronous mode), then exit
  carla_world.py tick [--dt 0.05]       synchronous mode, tick at wall-clock pace forever

The planning nodes run on wall-clock timers. In synchronous mode the ROS bridge ticks
CARLA as fast as it can, so with a light sensor set the simulation runs several times
faster than real time and the controller effectively runs at a fraction of its rate.
This ticker keeps simulated time equal to wall time; run the bridge with passive:=True.
"""
import argparse
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["load", "tick"])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--town", default="Town01")
    ap.add_argument("--dt", type=float, default=0.05)
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()

    if args.mode == "load":
        if not world.get_map().name.endswith(args.town):
            world = client.load_world(args.town)
        settings = world.get_settings()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)
        print(f"loaded {world.get_map().name}")
        return

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = args.dt
    world.apply_settings(settings)
    start = time.monotonic()
    k = 0
    try:
        while True:
            world.tick()
            k += 1
            lag = start + k * args.dt - time.monotonic()
            if lag > 0:
                time.sleep(lag)
            elif lag < -0.5:  # fell behind (slow frame): resync instead of bursting
                start, k = time.monotonic(), 0
    finally:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)


if __name__ == "__main__":
    main()
