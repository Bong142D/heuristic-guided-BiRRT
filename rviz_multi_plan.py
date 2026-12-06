#!/usr/bin/env python3
"""Play back the phase 2 plan (coordinate_multi.py) of one scenario in RViz, robots at their real size.

Publishes, in frame "map":
  /multi_plan/map      nav_msgs/OccupancyGrid, the map (repeated for every method, side by side)
  /multi_plan/static   visualization_msgs/MarkerArray, paths, conflict zones, goals, labels
  /multi_plan/robots   visualization_msgs/MarkerArray, robots (discs of radius r) and a clock

One copy of the map per method, shifted along x by --gap metres, so M3 and M5 play side by side on
the same clock. A robot standing still is drawn darker; a red disc marks two robots
closer than 2r (only with --delays, by timetable). Around every robot a faint disc of its colour
(--halo, 4 m) lets it be seen with the whole map in view; a black disc behind it means it is
standing still. Zoom in to see the robot itself.

Run (Ubuntu-20.04, ROS Noetic):
  source /opt/ros/noetic/setup.bash
  roscore &
  python3 rviz_multi_plan.py <result.json> --scenario 142 --speed 10 &
  rviz -d rviz/multi_plan.rviz
"""
import argparse
import os

import numpy as np
import rospy
from geometry_msgs.msg import Point, Pose, Quaternion
from nav_msgs.msg import MapMetaData, OccupancyGrid
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

import coordinate_multi as cm
import multi_common as mc
from animate_multi_plan import collisions, timed_plan

PALETTE = [(0.12, 0.47, 0.71), (1.0, 0.5, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16), (0.58, 0.4, 0.74),
           (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.5, 0.5, 0.5), (0.74, 0.74, 0.13), (0.09, 0.75, 0.81)]


def rgba(c, a=1.0):
    return ColorRGBA(c[0], c[1], c[2], a)


def marker(ns, mid, kind, scale, color, z=0.0):
    m = Marker()
    m.header.frame_id = "map"
    m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.pose.position.z = z
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color = color
    return m


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("result")
    p.add_argument("--scenario", type=int, required=True)
    p.add_argument("--trial", type=int, default=0)
    p.add_argument("--methods", default="fconnect+reserve,fconnect+aware")
    p.add_argument("--labels", default="M3 (reserve),M5 (aware + fallback)")
    p.add_argument("--dataset-root", default="/home/huy/rrt/dataset_maps_200x200")
    p.add_argument("--eps", type=float, default=0.2)
    p.add_argument("--v-max", type=float, default=1.0)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--delays", action="store_true", help="first method only, with the RQ5 delays: by order vs by timetable")
    p.add_argument("--delay-p", type=float, default=0.5)
    p.add_argument("--delay-max", type=float, default=20.0)
    p.add_argument("--speed", type=float, default=10.0, help="simulated seconds per real second")
    p.add_argument("--rate", type=float, default=20.0, help="updates per real second")
    p.add_argument("--gap", type=float, default=220.0, help="x shift between the copies, m")
    p.add_argument("--loop", action="store_true", help="start again after the end")
    p.add_argument("--halo", type=float, default=4.0, help="diameter of the see-from-afar disc around a robot, m (0: off)")
    a = p.parse_args(rospy.myargv()[1:])

    data = mc.load_json(a.result)
    env = os.path.basename(os.path.dirname(os.path.abspath(a.result)))
    name = os.path.basename(a.result).replace("_result.json", "")
    grid = mc.load_occupancy(os.path.join(a.dataset_root, env, name + ".pcd"))
    inflated = mc.inflate(grid, 0.5 * data["D"])
    radius = data["robot_radius"]

    methods, labels = a.methods.split(","), a.labels.split(",")
    panels = []

    def get_run(m):
        return next(r for r in data["runs"] if r["scenario"] == a.scenario and r["trial"] == a.trial and r["method"] == m)

    if a.delays:
        run = get_run(methods[0])
        plan, orders, t, rng = timed_plan(run, a.eps, a.v_max, a.seed)
        delays = cm.draw_delays(plan, rng, a.delay_p, a.delay_max)
        td, _ = plan.schedule(orders, delays)
        tag = labels[0].split(" ")[0]
        panels = [(tag + ", by order", plan, plan.profiles(td, delays)),
                  (tag + ", by timetable", plan, [cm.shift_profile(T, S, *d) if d is not None else (T, S)
                                                  for (T, S), d in zip(plan.profiles(t), delays)])]
    else:
        for m, label in zip(methods, labels):
            plan, orders, t, rng = timed_plan(get_run(m), a.eps, a.v_max, a.seed)
            panels.append((label, plan, plan.profiles(t)))
    hits = [collisions(plan, prof, limit=2 * radius) if a.delays else [] for _, plan, prof in panels]
    end = max(T[-1] for _, _, prof in panels for T, _ in prof)

    rospy.init_node("multi_plan_player")
    latched = dict(queue_size=1, latch=True)
    pub_map = rospy.Publisher("/multi_plan/map", OccupancyGrid, **latched)
    pub_static = rospy.Publisher("/multi_plan/static", MarkerArray, **latched)
    pub_robots = rospy.Publisher("/multi_plan/robots", MarkerArray, queue_size=1)

    # map: copies side by side, 0.5 m cells, 0 free, 30 inflated, 100 obstacle
    n = grid.shape[0]
    cells = np.zeros(grid.shape, dtype=np.int8)
    cells[inflated] = 30
    cells[grid] = 100
    copies = len(panels)
    cols = int(round(a.gap / 0.5))
    big = np.full((n, cols * (copies - 1) + n), -1, dtype=np.int8)  # [y, x]
    for i in range(copies):
        big[:, i * cols:i * cols + n] = cells.T
    og = OccupancyGrid()
    og.header = Header(frame_id="map", stamp=rospy.Time.now())
    og.info = MapMetaData(resolution=0.5, width=big.shape[1], height=big.shape[0],
                          origin=Pose(Point(-100.0, -100.0, -0.05), Quaternion(0, 0, 0, 1)))
    og.data = big.flatten().tolist()
    pub_map.publish(og)

    static = MarkerArray()
    mid = 0
    for i, (label, plan, prof) in enumerate(panels):
        dx = i * a.gap
        for r, (path, arcs) in enumerate(plan.paths):
            c = PALETTE[r % len(PALETTE)]
            m = marker("paths", mid, Marker.LINE_STRIP, (0.25, 0, 0), rgba(c, 0.8), 0.02)
            m.points = [Point(x + dx, y, 0.02) for x, y in path]
            static.markers.append(m)
            mid += 1
            g = marker("goals", mid, Marker.CYLINDER, (2 * radius, 2 * radius, 0.05), rgba(c, 0.5), 0.03)
            g.pose.position.x, g.pose.position.y = path[-1][0] + dx, path[-1][1]
            static.markers.append(g)
            mid += 1
        z = marker("zones", mid, Marker.LINE_LIST, (0.5, 0, 0), rgba((1, 0, 0), 0.45), 0.04)
        for zone in plan.zones:
            for r, s0, s1 in ((zone["a"], zone["a_in"], zone["a_out"]), (zone["b"], zone["b_in"], zone["b_out"])):
                path, arcs = plan.paths[r]
                s = np.linspace(s0, s1, max(2, int((s1 - s0) / 0.5) + 2))
                xs, ys = np.interp(s, arcs, path[:, 0]) + dx, np.interp(s, arcs, path[:, 1])
                for k in range(len(s) - 1):
                    z.points += [Point(xs[k], ys[k], 0.04), Point(xs[k + 1], ys[k + 1], 0.04)]
        static.markers.append(z)
        mid += 1
        txt = marker("labels", mid, Marker.TEXT_VIEW_FACING, (0, 0, 8.0), rgba((0, 0, 0)), 2.0)
        txt.pose.position.x, txt.pose.position.y = dx, 112.0
        txt.text = label
        static.markers.append(txt)
        mid += 1
    pub_static.publish(static)

    rate = rospy.Rate(a.rate)
    t0 = rospy.get_time()
    rospy.loginfo("playing %s/%s scenario %d, %.0f s of plan at x%.0f", env, name, a.scenario, end, a.speed)
    while not rospy.is_shutdown():
        t = (rospy.get_time() - t0) * a.speed
        if t > end + 10:
            if not a.loop:
                t = end
            else:
                t0 = rospy.get_time()
                t = 0.0
        out = MarkerArray()
        mid = 0
        for i, (label, plan, prof) in enumerate(panels):
            dx = i * a.gap
            waiting = 0
            for r, (T, S) in enumerate(prof):
                s = np.interp(t, T, S)
                still = t < T[-1] and np.interp(t + 0.5, T, S) - s < 1e-6
                waiting += still
                path, arcs = plan.paths[r]
                x, y = np.interp(s, arcs, path[:, 0]) + dx, np.interp(s, arcs, path[:, 1])
                c = PALETTE[r % len(PALETTE)]
                body = marker("robots", mid, Marker.CYLINDER, (2 * radius, 2 * radius, 0.4),
                              rgba(tuple(0.45 * v for v in c) if still else c), 0.2)
                body.pose.position.x, body.pose.position.y = x, y
                out.markers.append(body)
                mid += 1
                # halo: not the robot's size, only so it can be seen with the whole map in view
                halo = marker("halo", mid, Marker.CYLINDER, (a.halo, a.halo, 0.05), rgba(c, 0.35), 0.01)
                halo.pose.position.x, halo.pose.position.y = x, y
                out.markers.append(halo)
                mid += 1
                ring = marker("waiting", mid, Marker.CYLINDER, (1.6 * a.halo, 1.6 * a.halo, 0.04),
                              rgba((0, 0, 0), 0.85 if still else 0.0), 0.0)
                ring.pose.position.x, ring.pose.position.y = x, y
                out.markers.append(ring)
                mid += 1
            seen = [h for h in hits[i] if h[0] <= t]
            for k, (_, hx, hy) in enumerate(seen):
                hm = marker("collisions", 1000 * (i + 1) + k, Marker.CYLINDER, (3.0, 3.0, 0.1), rgba((1, 0, 0), 0.8), 0.5)
                hm.pose.position.x, hm.pose.position.y = hx + dx, hy
                out.markers.append(hm)
            clock = marker("clock", 900 + i, Marker.TEXT_VIEW_FACING, (0, 0, 6.0), rgba((0, 0, 0)), 2.0)
            clock.pose.position.x, clock.pose.position.y = dx, 104.0
            done = sum(t >= T[-1] for T, _ in prof)
            clock.text = "t = %.0f s   waiting: %d   at goal: %d/%d%s" % (
                t, waiting, done, len(prof), ("   collisions: %d" % len(seen)) if a.delays else "")
            out.markers.append(clock)
        pub_robots.publish(out)
        rate.sleep()


if __name__ == "__main__":
    main()
