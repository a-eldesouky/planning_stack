"""Scenario definitions. Locations are searched on the CARLA map at run time, so the
scenarios depend only on Town01's topology, not on hand-copied coordinates."""
import math

import carla

from recorder import look_at

from runner import Scenario, lane_forward, set_all_lights, to_ros, wp_goal, wrap


def heading(wp):
    return math.radians(wp.transform.rotation.yaw)


def straight_run(wp, length, step=2.0):
    """True if the lane ahead of wp is junction-free and straight for `length` metres."""
    cur, h0, s = wp, heading(wp), 0.0
    while s < length:
        nxt = cur.next(step)
        if not nxt or len(nxt) > 1:
            return False
        cur = nxt[0]
        if cur.is_junction or abs(wrap(heading(cur) - h0)) > math.radians(3):
            return False
        s += step
    return True


def straight_back(wp, length, step=2.0):
    cur, h0, s = wp, heading(wp), 0.0
    while s < length:
        prv = cur.previous(step)
        if not prv or len(prv) > 1:
            return None
        cur = prv[0]
        if cur.is_junction or abs(wrap(heading(cur) - h0)) > math.radians(3):
            return None
        s += step
    return cur


def find_straight(sim, length, skip=0):
    cands = []
    for wp in sim.map.generate_waypoints(4.0):
        if wp.lane_type != carla.LaneType.Driving or wp.is_junction:
            continue
        if straight_run(wp, length):
            cands.append(wp)
    cands.sort(key=lambda w: (w.road_id, w.lane_id, round(w.s)))
    # spread out: keep only one candidate per road/lane
    seen, unique = set(), []
    for w in cands:
        if (w.road_id, w.lane_id) not in seen:
            seen.add((w.road_id, w.lane_id))
            unique.append(w)
    return unique[skip % len(unique)]


def find_light_approach(sim, approach=45.0, exit_len=35.0, skip=0):
    """A traffic light whose stop line has a straight approach and a straight exit."""
    found = []
    for tl in sorted(sim.world.get_actors().filter("traffic.traffic_light"), key=lambda a: a.id):
        for stop_wp in tl.get_stop_waypoints():
            start = straight_back(stop_wp, approach)
            if start is None:
                continue
            exit_wp = lane_forward(stop_wp, exit_len)
            if abs(wrap(heading(exit_wp) - heading(stop_wp))) > math.radians(5):
                continue
            if exit_wp.is_junction:
                continue
            found.append((tl, stop_wp, start, exit_wp))
    return found[skip % len(found)]


def camera_at(anchor, forward, right, up, target_forward, target_up=1.0):
    """Fixed camera placed relative to a waypoint transform, looking along its lane."""
    f, r = anchor.get_forward_vector(), anchor.get_right_vector()
    base = anchor.location
    eye = carla.Location(base.x + f.x * forward + r.x * right, base.y + f.y * forward + r.y * right,
                         base.z + up)
    target = carla.Location(base.x + f.x * target_forward, base.y + f.y * target_forward,
                            base.z + target_up)
    return carla.Transform(eye, look_at(eye, target))


def ego_front(rec, ego):
    r = rec.rows[-1]
    half = ego.bounding_box.extent.x + ego.bounding_box.location.x
    return r["x"] + half * math.cos(r["yaw"]), r["y"] + half * math.sin(r["yaw"])


def along(stop_wp, px, py):
    """Signed distance of a ROS-frame point before the stop line (positive = not crossed)."""
    sx, sy = to_ros(stop_wp.transform.location)
    h = -heading(stop_wp)
    return (sx - px) * math.cos(h) + (sy - py) * math.sin(h)


def stopped_for(rec, seconds, v=0.05):
    n = int(seconds / 0.05)
    return len(rec.rows) > n and all(r["v"] < v for r in rec.rows[-n:])


def has_moved(rec, v=1.0):
    return any(r["v"] > v for r in rec.rows)


# ----------------------------------------------------------------------------- scenarios

class TurnsCourse(Scenario):
    """Several junction turns in a row; checks tracking, turn speed and lane keeping."""
    name = "turns_course"
    title = "Junction turns: 3 left, 3 right"
    timeout = 150.0
    # 3 left + 3 right turns, ~520 m (picked with CARLA's GlobalRoutePlanner)
    start_idx, goal_idx = 240, 58

    def setup(self):
        set_all_lights(self.sim, carla.TrafficLightState.Green)
        sps = self.sim.map.get_spawn_points()
        self.start = sps[self.args_start()]
        self.goal_wp = self.sim.map.get_waypoint(sps[self.args_goal()].location)
        return self.start

    def args_start(self):
        return self.start_idx

    def args_goal(self):
        return self.goal_idx

    def goal(self):
        return wp_goal(self.goal_wp)

    def step(self, rec):
        return self.goal_reached(rec)

    def judge(self, s, rec):
        notes, ok = [], True
        if not s["finished"]:
            ok = False
            notes.append("goal not reached")
        if s["collisions"]:
            ok = False
            notes.append(f"collision {s['collisions']}")
        if s.get("max_route_offset_turning") is not None and s["max_route_offset_turning"] > 1.0:
            ok = False
            notes.append(f"turn offset {s['max_route_offset_turning']} m > 1.0")
        if s.get("max_abs_a_lat", 0) > 3.5:
            ok = False
            notes.append(f"lateral accel {s['max_abs_a_lat']} > 3.5")
        solid = [t for t in s["lane_invasion_types"] if "Solid" in t]
        if solid:
            ok = False
            notes.append(f"crossed {solid}")
        return ok, notes


class RedLight(Scenario):
    """Approach a red light, stop before the line, go when it turns green."""
    name = "red_light"
    title = "Red light: stop at the line, go on green"
    timeout = 70.0
    light_skip = 0

    def setup(self):
        self.tl, self.stop_wp, start, self.exit_wp = find_light_approach(
            self.sim, skip=self.light_skip)
        with self.sim.lock:
            for other in self.tl.get_group_traffic_lights():
                other.set_state(carla.TrafficLightState.Green)
                other.freeze(True)
            self.tl.set_state(carla.TrafficLightState.Red)
        self.phase = "red"
        self.min_margin = float("inf")
        self.stop_margin = None
        self.green_t = None
        self.go_delay = None
        return start.transform

    def goal(self):
        return wp_goal(self.exit_wp)

    def cinematic(self):
        # Across the junction, looking back down the approach lane.
        return camera_at(self.stop_wp.transform, forward=14.0, right=6.0, up=6.0,
                         target_forward=-12.0)

    def light_state(self):
        return str(self.tl.get_state()).lower()

    def step(self, rec):
        if not rec.rows:
            return False
        fx, fy = ego_front(rec, self.ego)
        margin = along(self.stop_wp, fx, fy)
        if self.phase == "red":
            self.min_margin = min(self.min_margin, margin)
            if has_moved(rec) and stopped_for(rec, 4.0):
                self.stop_margin = margin
                with self.sim.lock:
                    self.tl.set_state(carla.TrafficLightState.Green)
                self.phase = "green"
                self.green_t = rec.rows[-1]["t"]
        elif self.phase == "green":
            if self.go_delay is None and rec.rows[-1]["v"] > 0.5:
                self.go_delay = rec.rows[-1]["t"] - self.green_t
            return self.goal_reached(rec)
        return False

    def judge(self, s, rec):
        notes, ok = [], True
        s["stop_margin_m"] = None if self.stop_margin is None else round(self.stop_margin, 2)
        s["min_margin_while_red_m"] = round(self.min_margin, 2)
        s["go_delay_s"] = None if self.go_delay is None else round(self.go_delay, 2)
        s["light_id"] = self.tl.id
        if self.stop_margin is None:
            return False, ["never stopped at the red light"]
        if self.min_margin < 0.0:
            ok = False
            notes.append(f"front bumper crossed the stop line by {-self.min_margin:.2f} m while red")
        if self.stop_margin > 8.0:
            ok = False
            notes.append(f"stopped {self.stop_margin:.1f} m before the line (too early)")
        if self.go_delay is None or self.go_delay > 5.0:
            ok = False
            notes.append(f"slow or no start after green ({self.go_delay})")
        if not s["finished"]:
            ok = False
            notes.append("goal not reached")
        if s["collisions"]:
            ok = False
            notes.append(f"collision {s['collisions']}")
        return ok, notes

    def teardown(self):
        super().teardown()
        with self.sim.lock:
            for other in self.tl.get_group_traffic_lights():
                other.set_state(carla.TrafficLightState.Green)


class QueueAtRed(RedLight):
    """A car is already waiting at the red light; the ego must stop behind it, not at the line."""
    name = "queue_at_red"
    title = "Red light with a car already waiting"
    timeout = 80.0

    def setup(self):
        start = super().setup()
        npc_wp = self.stop_wp.previous(4.5)[0]
        self.actors["lead"] = self.sim.spawn_vehicle(npc_wp.transform)
        with self.sim.lock:
            self.actors["lead"].apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        self.stop_gap = None
        self.min_gap = float("inf")
        return start

    def step(self, rec):
        if rec.rows and "lead" in rec.rows[-1]["gaps"]:
            self.min_gap = min(self.min_gap, rec.rows[-1]["gaps"]["lead"])
        was_red = self.phase == "red"
        done = super().step(rec)
        if was_red and self.phase == "green":
            self.stop_gap = rec.rows[-1]["gaps"].get("lead")
            lead = self.actors["lead"]
            with self.sim.lock:
                lead.apply_control(carla.VehicleControl(hand_brake=False, brake=0.0))
                lead.enable_constant_velocity(carla.Vector3D(4.0, 0.0, 0.0))
        lead = self.actors.get("lead")
        if self.phase == "green" and lead is not None and lead.is_alive and rec.rows:
            g = rec.rows[-1]["gaps"].get("lead", 0)
            if g > 30.0:
                with self.sim.lock:
                    lead.destroy()
                del self.actors["lead"]
                self.sim_removed = True
        return done

    def judge(self, s, rec):
        ok, notes = super().judge(s, rec)
        # stopping behind the queue is the point here, so "too early" relative to the line is expected
        notes = [n for n in notes if "too early" not in n]
        ok = not notes
        s["stop_gap_to_lead_m"] = None if self.stop_gap is None else round(self.stop_gap, 2)
        s["min_gap_to_lead_m"] = round(self.min_gap, 2)
        if self.stop_gap is None:
            return False, notes + ["never stopped behind the queued car"]
        if not (1.5 <= self.stop_gap <= 6.0):
            ok = False
            notes.append(f"queue gap {self.stop_gap:.2f} m outside [1.5, 6.0]")
        return ok, notes


class FollowThenHardBrake(Scenario):
    """Follow a slower car, then the car brakes hard to a stop."""
    name = "follow_then_hard_brake"
    title = "Follow at 4 m/s, then the lead car brakes hard"
    timeout = 60.0
    lead_speed = 4.0
    brake_after = 28.0

    def setup(self):
        start = find_straight(self.sim, 170.0)
        self.start_wp = start
        lead_wp = lane_forward(start, 22.0)
        self.goal_wp = lane_forward(start, 165.0)
        self.actors["lead"] = self.sim.spawn_vehicle(lead_wp.transform)
        self.t0 = None
        self.braked = False
        self.follow_gaps, self.follow_speeds = [], []
        self.min_gap_after_brake = float("inf")
        self.start_wp = start
        return start.transform

    def cinematic(self):
        # Beside the road where the lead car brakes (about 22 + 4 m/s * 28 s ahead).
        return camera_at(self.start_wp.transform, forward=140.0, right=-8.0, up=5.0,
                         target_forward=118.0)

    def goal(self):
        return wp_goal(self.goal_wp)

    def step(self, rec):
        if not rec.rows:
            return False
        r = rec.rows[-1]
        lead = self.actors["lead"]
        if self.t0 is None:                 # lead pulls away as soon as the goal is sent
            self.t0 = r["t"]
            with self.sim.lock:
                lead.enable_constant_velocity(carla.Vector3D(self.lead_speed, 0, 0))
        if self.t0 is None:
            return False
        t = r["t"] - self.t0
        gap = r["gaps"].get("lead")
        if not self.braked and t > self.brake_after - 10.0 and gap is not None:
            self.follow_gaps.append(gap)
            self.follow_speeds.append(r["v"])
        if not self.braked and t > self.brake_after:
            with self.sim.lock:
                lead.disable_constant_velocity()
                lead.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            self.braked = True
            self.brake_t = r["t"]
        if self.braked and gap is not None:
            self.min_gap_after_brake = min(self.min_gap_after_brake, gap)
            return stopped_for(rec, 3.0)
        return False

    def judge(self, s, rec):
        notes, ok = [], True
        if self.follow_gaps:
            s["follow_gap_mean_m"] = round(sum(self.follow_gaps) / len(self.follow_gaps), 2)
            s["follow_gap_range_m"] = [round(min(self.follow_gaps), 2), round(max(self.follow_gaps), 2)]
            s["follow_speed_mean"] = round(sum(self.follow_speeds) / len(self.follow_speeds), 2)
            # constant time gap: standstill 3.0 m + 1.5 s * 4 m/s = 9 m
            if not 5.0 <= s["follow_gap_mean_m"] <= 13.0:
                ok = False
                notes.append(f"following gap {s['follow_gap_mean_m']} m not near 9 m")
            if abs(s["follow_speed_mean"] - self.lead_speed) > 0.8:
                ok = False
                notes.append(f"speed {s['follow_speed_mean']} not matching lead {self.lead_speed}")
        else:
            ok = False
            notes.append("never followed the lead car")
        s["min_gap_after_brake_m"] = round(self.min_gap_after_brake, 2)
        if not self.braked or self.min_gap_after_brake == float("inf"):
            ok = False
            notes.append("lead never braked")
        elif self.min_gap_after_brake < 1.0:
            ok = False
            notes.append(f"closed to {self.min_gap_after_brake:.2f} m after the hard brake")
        if not s["finished"]:
            ok = False
            notes.append("did not come to a stop behind the lead")
        if s["collisions"]:
            ok = False
            notes.append(f"collision {s['collisions']}")
        return ok, notes


class AvoidParkedCar(Scenario):
    """A car parked in the ego lane on a straight road; pass it and come back to the lane."""
    name = "avoid_parked_car"
    title = "Parked car in the lane: pass and return"
    timeout = 70.0

    def setup(self):
        start = find_straight(self.sim, 120.0, skip=1)
        car_wp = lane_forward(start, 35.0)
        self.goal_wp = lane_forward(start, 110.0)
        self.actors["parked"] = self.sim.spawn_vehicle(car_wp.transform)
        with self.sim.lock:
            self.actors["parked"].apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        self.min_gap = float("inf")
        self.car_wp = car_wp
        return start.transform

    def goal(self):
        return wp_goal(self.goal_wp)

    def step(self, rec):
        if rec.rows:
            g = rec.rows[-1]["gaps"].get("parked")
            if g is not None:
                self.min_gap = min(self.min_gap, g)
        return self.goal_reached(rec)

    def cinematic(self):
        # Ahead of the parked car on the far side of the oncoming lane, looking back.
        return camera_at(self.car_wp.transform, forward=10.0, right=-8.0, up=4.5,
                         target_forward=-4.0)

    def judge(self, s, rec):
        notes, ok = [], True
        s["min_clearance_m"] = round(self.min_gap, 2)
        if s["collisions"]:
            ok = False
            notes.append(f"collision {s['collisions']}")
        if not s["finished"]:
            ok = False
            notes.append("goal not reached")
        if self.min_gap < 0.3:
            ok = False
            notes.append(f"clearance {self.min_gap:.2f} m < 0.3")
        if "avoidance" not in s["behavior_reasons"]:
            ok = False
            notes.append("avoidance was never requested")
        return ok, notes


ALL = [TurnsCourse, RedLight, QueueAtRed, FollowThenHardBrake, AvoidParkedCar]
