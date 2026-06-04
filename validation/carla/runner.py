#!/usr/bin/env python3
"""Closed-loop CARLA validation for the planning stack.

This process owns the simulation clock: CARLA runs in synchronous mode with a fixed
0.05 s step and this script ticks it at wall-clock pace, so the stack (which uses wall
timers) sees real time. The ROS bridge runs in passive mode next to it.

For every scenario the runner teleports the ego, places other actors, sets traffic
lights, starts the planning stack fresh, sends a goal and records metrics measured
from CARLA itself (not from the stack's own topics), then stops the stack.

CARLA must already be running with the bridge in passive mode and the ego spawned;
run.sh does all of that. Results go to <out>/results.json, one trace.json per scenario.

Usage: runner.py --out <dir> [--only name,name] [--vehicle-params file]
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import carla
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from planning_msgs.msg import BehaviorCommand, Route, Trajectory
from derived_object_msgs.msg import ObjectArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

DT = 0.05
HERE = os.path.dirname(os.path.abspath(__file__))


# ----------------------------------------------------------------------------- geometry

def to_ros(loc):
    return loc.x, -loc.y


def ros_yaw(rot):
    return -math.radians(rot.yaw)


def wrap(a):
    return math.remainder(a, 2.0 * math.pi)


def box_polygon(actor_tf, bbox):
    """Ground-plane corners of an actor bounding box, CARLA frame."""
    verts = bbox.get_world_vertices(actor_tf)
    pts = sorted({(round(v.x, 3), round(v.y, 3)) for v in verts})
    # convex hull (monotone chain) of the 8 projected vertices
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def seg_point_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def polygon_distance(P, Q):
    """Minimum distance between two convex polygons (0 if they overlap)."""
    def inside(p, poly):
        sign = None
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            c = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
            s = c >= 0
            if sign is None:
                sign = s
            elif s != sign:
                return False
        return True
    if any(inside(p, Q) for p in P) or any(inside(q, P) for q in Q):
        return 0.0
    d = float("inf")
    for poly_a, poly_b in ((P, Q), (Q, P)):
        for p in poly_a:
            for i in range(len(poly_b)):
                d = min(d, seg_point_dist(p, poly_b[i], poly_b[(i + 1) % len(poly_b)]))
    return d


def polyline_offset(px, py, pts):
    """Unsigned distance from a point to a polyline and the arc length of the projection."""
    best, best_s, s = float("inf"), 0.0, 0.0
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        if L < 1e-6:
            continue
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (L * L)))
        d = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
        if d < best:
            best, best_s = d, s + t * L
        s += L
    return best, best_s


# ----------------------------------------------------------------------------- ROS side

class RosIo(Node):
    def __init__(self):
        super().__init__("carla_validation_runner")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.route = None
        self.last_cmd = None
        self.cmd_reasons = {}
        self.create_subscription(Route, "/mission_planner/route", self._on_route, latched)
        self.create_subscription(BehaviorCommand, "/behavior_planner/behavior_command",
                                 self._on_cmd, 10)
        self.profiles = []
        self.create_subscription(Trajectory, "/velocity_profiler/trajectory", self._on_prof, 10)
        self.lp = []
        self.create_subscription(Trajectory, "/local_planner/trajectory", self._on_lp, 10)
        self.objs = []
        self.create_subscription(ObjectArray, "/carla/ego_vehicle/objects", self._on_objs, 10)

    def _on_objs(self, msg):
        self.objs.append((time.time(), msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec,
                          [(o.id, round(o.pose.position.x, 2), round(o.pose.position.y, 2),
                            round(o.twist.linear.x, 2), round(o.twist.linear.y, 2)) for o in msg.objects]))

    def _on_prof(self, msg):
        pts = msg.points
        self.profiles.append([(round(p.pose.position.x, 2), round(p.pose.position.y, 2),
                               round(p.longitudinal_velocity_mps, 2)) for p in pts[::4]])

    def _on_lp(self, msg):
        pts = msg.points
        self.lp.append([(round(p.pose.position.x, 2), round(p.pose.position.y, 2),
                         round(p.max_velocity_mps, 2), p.is_stop_point) for p in pts[::4]])

    def reset(self):
        self.route = None
        self.last_cmd = None
        self.cmd_reasons = {}
        self.profiles = []
        self.lp = []
        self.cmds = []
        self.objs = []

    def _on_route(self, msg):
        self.route = [(w.x, w.y) for w in msg.waypoints]

    def _on_cmd(self, msg):
        self.last_cmd = msg
        self.cmds.append((msg.reason, round(msg.speed_limit, 2),
                          [(s.reason, round(s.distance, 2)) for s in msg.stops]))
        self.cmd_reasons[msg.reason] = self.cmd_reasons.get(msg.reason, 0) + 1

    def send_goal(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.pose.position.x, g.pose.position.y = x, y
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(g)


# ----------------------------------------------------------------------------- CARLA side

class Sim:
    def __init__(self, host, port):
        self.client = carla.Client(host, port)
        self.client.set_timeout(60.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith("Town01"):
            self.world = self.client.load_world("Town01")
        s = self.world.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = DT
        self.world.apply_settings(s)
        self.map = self.world.get_map()
        self.bp = self.world.get_blueprint_library()
        self.lock = threading.Lock()
        self.on_tick = None
        self.frames = 0
        self.lag_events = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        t0 = time.monotonic()
        k = 0
        while not self._stop.is_set():
            with self.lock:
                self.world.tick()
                self.frames += 1
                if self.on_tick is not None:
                    try:
                        self.on_tick(self.world.get_snapshot())
                    except Exception as e:  # keep the clock running no matter what
                        print("on_tick error:", repr(e), flush=True)
            k += 1
            target = t0 + k * DT
            now = time.monotonic()
            if now < target:
                time.sleep(target - now)
            elif now - target > 0.5:
                self.lag_events += 1
                t0, k = now, 0

    def wait(self, seconds):
        time.sleep(seconds)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=5)
        s = self.world.get_settings()
        s.synchronous_mode = False
        s.fixed_delta_seconds = None
        self.world.apply_settings(s)

    def ego(self):
        for a in self.world.get_actors().filter("vehicle.*"):
            if a.attributes.get("role_name") == "ego_vehicle":
                return a
        return None

    def spawn_vehicle(self, transform, blueprint="vehicle.audi.a2"):
        bp = self.bp.find(blueprint)
        bp.set_attribute("role_name", "npc")
        transform.location.z += 0.3
        actor = self.world.try_spawn_actor(bp, transform)
        if actor is None:
            raise RuntimeError(f"could not spawn {blueprint} at {transform}")
        return actor


# ----------------------------------------------------------------------------- scenario plumbing

class Recorder:
    """Per-tick log of ego state, measured from CARLA."""

    def __init__(self, sim, ego, others, ros=None, light_fn=None):
        self.sim, self.ego, self.others = sim, ego, others
        self.ros, self.light_fn = ros, light_fn
        self.rows = []
        self.collisions = []
        self.invasions = []
        bp = sim.bp
        self.col = sim.world.spawn_actor(bp.find("sensor.other.collision"), carla.Transform(),
                                         attach_to=ego)
        self.inv = sim.world.spawn_actor(bp.find("sensor.other.lane_invasion"), carla.Transform(),
                                         attach_to=ego)
        self.col.listen(lambda e: self.collisions.append(
            (e.timestamp, e.other_actor.type_id, e.other_actor.id)))
        self.inv.listen(lambda e: self.invasions.append(
            (e.timestamp, sorted({str(m.type) for m in e.crossed_lane_markings}))))

    def tick(self, snap):
        es = snap.find(self.ego.id)
        if es is None:
            return
        tf, v, w = es.get_transform(), es.get_velocity(), es.get_angular_velocity()
        speed = math.hypot(v.x, v.y)
        yaw_rate = -math.radians(w.z)          # ROS sign
        ctrl = self.ego.get_control()
        row = {
            "frame": snap.frame,
            "t": snap.timestamp.elapsed_seconds,
            "x": tf.location.x, "y": -tf.location.y, "yaw": ros_yaw(tf.rotation),
            "v": speed, "yaw_rate": yaw_rate, "a_lat": speed * yaw_rate,
            "steer": ctrl.steer, "throttle": ctrl.throttle, "brake": ctrl.brake,
        }
        ego_poly = box_polygon(tf, self.ego.bounding_box)
        gaps = {}
        for name, actor in self.others.items():
            s = snap.find(actor.id)
            if s is None:
                continue
            gaps[name] = polygon_distance(ego_poly, box_polygon(s.get_transform(),
                                                                actor.bounding_box))
            ov = s.get_velocity()
            gaps[name + "_v"] = math.hypot(ov.x, ov.y)
        row["gaps"] = gaps
        cmd = self.ros.last_cmd if self.ros is not None else None
        if cmd is not None:
            avoid = cmd.maneuver == BehaviorCommand.MANEUVER_AVOID_OBSTACLE
            row["cmd"] = ("avoid, " if avoid else "") + cmd.reason.replace("_", " ")
        if self.light_fn is not None:
            row["light"] = self.light_fn()
        self.rows.append(row)

    def destroy(self):
        for s in (self.col, self.inv):
            s.stop()
            s.destroy()


class StackProcess:
    def __init__(self, overrides, log_dir, groot=False):
        env = dict(os.environ)
        env["ROS_LOG_DIR"] = log_dir
        os.makedirs(log_dir, exist_ok=True)
        self.out = open(os.path.join(log_dir, "launch.out"), "w")
        self.proc = subprocess.Popen(
            ["ros2", "launch", os.path.join(HERE, "stack.launch.py"), f"overrides:={overrides}",
             f"groot:={'true' if groot else 'false'}"],
            stdout=self.out, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def stop(self):
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=10)
        except Exception:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
        self.out.close()


def park_ego(sim, ego, transform):
    with sim.lock:
        ego.set_target_velocity(carla.Vector3D())
        ego.set_target_angular_velocity(carla.Vector3D())
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
        t = carla.Transform(transform.location + carla.Location(z=0.3), transform.rotation)
        ego.set_transform(t)


def set_all_lights(sim, state):
    with sim.lock:
        for tl in sim.world.get_actors().filter("traffic.traffic_light"):
            tl.set_state(state)
            tl.freeze(True)


def summarize(rec, ros, extra):
    rows = rec.rows
    out = dict(extra)
    out["duration_s"] = round(rows[-1]["t"] - rows[0]["t"], 2) if rows else 0
    out["collisions"] = [c[1] for c in rec.collisions]
    out["lane_invasions"] = len(rec.invasions)
    out["lane_invasion_types"] = sorted({t for _, ts in rec.invasions for t in ts})
    if rows:
        out["max_speed"] = round(max(r["v"] for r in rows), 2)
        out["max_abs_a_lat"] = round(max(abs(r["a_lat"]) for r in rows), 2)
        acc = [(b["v"] - a["v"]) / DT for a, b in zip(rows, rows[1:])]
        out["max_decel"] = round(-min(acc), 2) if acc else 0
    if ros.route and rows:
        rows = [r for r in rows if r["v"] > 0.2]          # driving only
        offs = [polyline_offset(r["x"], r["y"], ros.route)[0] for r in rows] or [0.0]
        turning = [o for o, r in zip(offs, rows) if abs(r["yaw_rate"]) > 0.15]
        straight = [o for o, r in zip(offs, rows) if abs(r["yaw_rate"]) <= 0.05]
        out["max_route_offset"] = round(max(offs), 2)
        out["max_route_offset_turning"] = round(max(turning), 2) if turning else None
        out["rms_route_offset_straight"] = (
            round(math.sqrt(sum(o * o for o in straight) / len(straight)), 3) if straight else None)
        turn_speeds = [r["v"] for r in rows if abs(r["yaw_rate"]) > 0.15]
        out["max_speed_turning"] = round(max(turn_speeds), 2) if turn_speeds else None
    out["behavior_reasons"] = ros.cmd_reasons
    return out


# ----------------------------------------------------------------------------- scenarios

def lane_forward(wp, dist, step=2.0):
    """Follow the lane forward `dist` metres, preferring the straightest option."""
    cur = wp
    travelled = 0.0
    while travelled < dist:
        nxt = cur.next(step)
        if not nxt:
            break
        cur = min(nxt, key=lambda w: abs(wrap(math.radians(w.transform.rotation.yaw -
                                                            cur.transform.rotation.yaw))))
        travelled += step
    return cur


class Scenario:
    name = "base"
    title = "scenario"
    timeout = 60.0

    def cinematic(self):
        """Fixed camera transform for the recording, or None."""
        return None

    def light_state(self):
        """Traffic light state shown in the recording HUD, or None."""
        return None

    def __init__(self, sim, ros, ego, args):
        self.sim, self.ros, self.ego, self.args = sim, ros, ego, args
        self.actors = {}
        self.result = {}
        self.ok = None

    def setup(self):
        raise NotImplementedError

    def goal(self):
        raise NotImplementedError

    def step(self, rec):
        """Called from the runner's main thread ~10 Hz. Return True when finished."""
        return False

    def judge(self, summary, rec):
        raise NotImplementedError

    def teardown(self):
        with self.sim.lock:
            for a in self.actors.values():
                if a.is_alive:
                    a.destroy()
        self.actors = {}

    def goal_reached(self, rec, tol=4.0):
        if not rec.rows:
            return False
        gx, gy, _ = self.goal()
        r = rec.rows[-1]
        return math.hypot(r["x"] - gx, r["y"] - gy) < tol and r["v"] < 0.3


def wp_goal(wp):
    x, y = to_ros(wp.transform.location)
    return x, y, ros_yaw(wp.transform.rotation)


def run_scenario(sc, sim, ros, ego, vehicle_params, out_dir):
    print(f"\n=== {sc.name}", flush=True)
    log_dir = os.path.join(out_dir, sc.name)
    os.makedirs(log_dir, exist_ok=True)
    start_tf = sc.setup()
    park_ego(sim, ego, start_tf)
    time.sleep(2.0)
    ros.reset()
    with sim.lock:
        rec = Recorder(sim, ego, sc.actors, ros, sc.light_state)
        rig = None
        if sc.args.record:
            from recorder import CameraRig
            rig = CameraRig(sim.world, ego, log_dir, sc.args.views.split(","), sc.cinematic())
    stack = StackProcess(vehicle_params, log_dir, groot=sc.args.groot)
    if sc.args.groot:
        # present.sh watches for this line to connect Groot2 before the goal is sent.
        print("STACK_STARTED", flush=True)
    time.sleep(14.0 if sc.args.groot else 6.0)  # nodes up, map loaded, odometry flowing
    gx, gy, gyaw = sc.goal()
    with sim.lock:
        sim.on_tick = rec.tick
    for _ in range(5):
        ros.send_goal(gx, gy, gyaw)
        time.sleep(0.2)
    t_end = time.time() + sc.timeout
    finished = False
    while time.time() < t_end:
        time.sleep(0.1)
        if rec.collisions:
            break
        if sc.step(rec):
            finished = True
            break
    with sim.lock:
        sim.on_tick = None
    stack.stop()
    with sim.lock:
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
    summary = summarize(rec, ros, {"scenario": sc.name, "finished": finished,
                                   "timed_out": not finished and not rec.collisions})
    ok, notes = sc.judge(summary, rec)
    summary["pass"] = bool(ok)
    summary["notes"] = notes
    with open(os.path.join(log_dir, "trace.json"), "w") as f:
        json.dump({"summary": summary, "rows": rec.rows, "route": ros.route,
                   "profiles": ros.profiles, "lp": ros.lp, "cmds": ros.cmds,
                   "objs": ros.objs}, f)
    with sim.lock:
        rec.destroy()
        if rig is not None:
            rig.destroy()
    sc.teardown()
    if rig is not None:
        import imageio_ffmpeg
        from recorder import encode
        views = sc.args.views.split(",") + (["cinematic"] if "cinematic" in rig.sensors else [])
        videos = encode(log_dir, sc.title, rec.rows, {r["frame"]: r.get("cmd") for r in rec.rows},
                        imageio_ffmpeg.write_frames, views)
        print("videos:", videos, flush=True)
    print(json.dumps(summary, indent=1), flush=True)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vehicle-params", default=os.path.join(
        get_package_share_directory("planning_stack_bringup"), "config", "prius.yaml"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--record", action="store_true", help="record camera videos per scenario")
    ap.add_argument("--views", default="chase,drone,top",
                    help="attached cameras (chase, drone, top); scenarios add a fixed one")
    ap.add_argument("--groot", action="store_true",
                    help="enable the behavior tree's Groot2 publisher (presentation recordings)")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    import scenarios  # noqa: E402  (lives next to this file)

    sim = Sim(args.host, args.port)
    rclpy.init()
    ros = RosIo()
    ex = SingleThreadedExecutor()
    ex.add_node(ros)
    threading.Thread(target=ex.spin, daemon=True).start()

    ego = None
    for _ in range(360):
        ego = sim.ego()
        if ego is not None:
            break
        time.sleep(0.5)
    if ego is None:
        print("ego_vehicle not found (is carla_spawn_objects running?)")
        sim.close()
        return 2

    wanted = [s for s in args.only.split(",") if s]
    results = []
    try:
        for cls in scenarios.ALL:
            if wanted and cls.name not in wanted:
                continue
            sc = cls(sim, ros, ego, args)
            try:
                results.append(run_scenario(sc, sim, ros, ego, args.vehicle_params, args.out))
            except Exception as e:
                import traceback
                traceback.print_exc()
                results.append({"scenario": cls.name, "pass": False, "notes": [f"error: {e!r}"]})
                sc.teardown()
    finally:
        with open(os.path.join(args.out, "results.json"), "w") as f:
            json.dump({"results": results, "lag_events": sim.lag_events}, f, indent=1)
        sim.close()
        ex.shutdown()
        ros.destroy_node()
        rclpy.shutdown()
    print("\n" + "\n".join(f"{'PASS' if r['pass'] else 'FAIL'}  {r['scenario']}: {r.get('notes')}"
                           for r in results))
    print(f"real-time lag events: {sim.lag_events}")
    return 0 if all(r["pass"] for r in results) else 1


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    sys.exit(main())
