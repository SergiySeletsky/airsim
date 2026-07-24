#!/usr/bin/env python3
"""Python ROS 2 bridge for ProjectAirSim VIO (replaces the broken C++ bridge).

Structure mirrors the proven smoke test for reliable arming: the projectairsim
flight runs in the MAIN thread (asyncio), while rclpy spins in a background
thread. Sensor callbacks (projectairsim pub-sub thread) publish ROS messages.

Run in the py3.14 venv with ROS sourced; sim + PX4 must already be up.
"""
import asyncio
import threading
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, Imu
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock

from projectairsim import ProjectAirSimClient, World, Drone

SCENE = "scene_px4_sitl.jsonc"
VEH = "Drone1"
NS = "/ProjectAirsim/Drone1"


def stamp(ns):
    t = Time()
    t.sec = int(ns // 1_000_000_000)
    t.nanosec = int(ns % 1_000_000_000)
    return t


class PyBridge(Node):
    def __init__(self):
        super().__init__("projectairsim_py_bridge")
        self.pub_img = self.create_publisher(Image, f"{NS}/DownCamera/scene_camera", 10)
        self.pub_chase = self.create_publisher(Image, f"{NS}/Chase/scene_camera", 5)
        self.pub_imu = self.create_publisher(Imu, f"{NS}/imu", 100)
        self.pub_pose = self.create_publisher(PoseStamped, f"{NS}/actual_pose", 100)
        self.pub_clock = self.create_publisher(Clock, "/clock", 20)

    def _pubclock(self, t):
        c = Clock(); c.clock = t; self.pub_clock.publish(c)

    def _pub_bgr(self, pub, m, frame):
        img = Image()
        img.header.stamp = stamp(m["time_stamp"]); img.header.frame_id = frame
        img.height = int(m["height"]); img.width = int(m["width"])
        img.encoding = "bgr8"; img.is_bigendian = 0; img.step = int(m["width"]) * 3
        img.data = bytes(m["data"])
        pub.publish(img)

    def on_cam(self, topic, m):
        try:
            self._pub_bgr(self.pub_img, m, "cam0"); self._pubclock(stamp(m["time_stamp"]))
        except Exception as e:
            self.get_logger().warning(f"cam cb: {e}")

    def on_chase(self, topic, m):
        try:
            self._pub_bgr(self.pub_chase, m, "chase")
        except Exception as e:
            self.get_logger().warning(f"chase cb: {e}")

    def on_imu(self, topic, m):
        try:
            im = Imu(); t = stamp(m["time_stamp"])
            im.header.stamp = t; im.header.frame_id = "imu0"
            o = m["orientation"]; im.orientation.w = float(o["w"]); im.orientation.x = float(o["x"]); im.orientation.y = float(o["y"]); im.orientation.z = float(o["z"])
            a = m["angular_velocity"]; im.angular_velocity.x = float(a["x"]); im.angular_velocity.y = float(a["y"]); im.angular_velocity.z = float(a["z"])
            l = m["linear_acceleration"]; im.linear_acceleration.x = float(l["x"]); im.linear_acceleration.y = float(l["y"]); im.linear_acceleration.z = float(l["z"])
            self.pub_imu.publish(im); self._pubclock(t)
        except Exception as e:
            self.get_logger().warning(f"imu cb: {e}")

    def on_pose(self, topic, m):
        try:
            p = PoseStamped(); t = stamp(m["time_stamp"])
            p.header.stamp = t; p.header.frame_id = "map"
            pos = m["position"]; p.pose.position.x = float(pos["x"]); p.pose.position.y = float(pos["y"]); p.pose.position.z = float(pos["z"])
            o = m["orientation"]; p.pose.orientation.w = float(o["w"]); p.pose.orientation.x = float(o["x"]); p.pose.orientation.y = float(o["y"]); p.pose.orientation.z = float(o["z"])
            self.pub_pose.publish(p)
        except Exception as e:
            self.get_logger().warning(f"pose cb: {e}")


async def _poll(log, what, fn, tries=40, delay=2.0):
    for i in range(tries):
        try:
            r = fn()
            if r is False:
                raise RuntimeError("returned False")
            log.info(f"{what} OK (attempt {i+1})"); return True
        except Exception as e:
            log.info(f"{what} not ready ({i+1}): {e}"); await asyncio.sleep(delay)
    return False


async def fly(node):
    log = node.get_logger()
    client = ProjectAirSimClient()
    client.connect()
    world = World(client, SCENE, delay_after_load_sec=2)
    drone = Drone(client, world, VEH)
    log.info("connected; arming before subscribing (avoids service starvation)")
    if not await _poll(log, "enable_api_control", drone.enable_api_control):
        log.error("enable_api_control failed"); return
    if not await _poll(log, "arm", drone.arm):
        log.error("arm failed"); return
    # start the VIO data stream now that we are armed
    client.subscribe(drone.sensors["DownCamera"]["scene_camera"], node.on_cam)
    client.subscribe(drone.sensors["IMU1"]["imu_kinematics"], node.on_imu)
    client.subscribe(drone.robot_info["actual_pose"], node.on_pose)
    try:
        client.subscribe(drone.sensors["Chase"]["scene_camera"], node.on_chase)
    except Exception as e:
        log.warning(f"no Chase cam: {e}")
    log.info("sensors subscribed: publishing down/chase cam + imu + actual_pose")
    await asyncio.sleep(3)  # brief static window for OpenVINS IMU init
    await (await drone.takeoff_async())
    # Keep altitude LOW (~5 m) for camera disparity; lots of lateral translation +
    # modest vertical wiggle for VIO observability. Net vertical ~0 so we don't climb away.
    legs = [
        (0, 0, -1.2, 3),                       # climb to ~4 m
        (5, 0, 0, 3), (0, 5, 0, 3), (-5, 0, 0, 3), (0, -5, 0, 3),   # 15 m box
        (0, 0, -1.0, 1), (0, 0, 1.0, 1),       # vertical wiggle (scale)
        (5, 5, 0, 3), (-5, -5, 0, 3), (5, -5, 0, 3), (-5, 5, 0, 3), # diagonals
        (0, 0, -0.8, 1), (0, 0, 0.8, 1),
    ]
    for vn, ve, vd, dur in legs:
        await (await drone.move_by_velocity_async(v_north=float(vn), v_east=float(ve), v_down=float(vd), duration=float(dur)))
    await (await drone.land_async())
    drone.disarm()
    log.info("FLIGHT DONE")
    time.sleep(3)
    client.disconnect()


def main():
    rclpy.init()
    node = PyBridge()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        asyncio.run(fly(node))
    except Exception as e:
        node.get_logger().error(f"bridge error: {e}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
