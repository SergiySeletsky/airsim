"""CI smoke test: PX4 SITL lockstep arm/takeoff/land on ProjectAirSim Blocks.

Headless — no ImageDisplay/OpenCV windows. Asserts altitude after takeoff and
touchdown after landing; exits 0 on PASS, 1 on FAIL so CI can gate on it.

Run from a directory whose sim_config/ contains scene_px4_sitl.jsonc
(e.g. ProjectAirSim/client/python/example_user_scripts) or pass --sim-config-path.
"""

import argparse
import asyncio
import sys

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import projectairsim_log

TAKEOFF_MIN_ALT_M = 1.5  # NED: z is negative going up
FLIGHT_TIMEOUT_SEC = 180


async def until_ok(what, fn, tries=30, delay=2.0):
    # PX4 dials the sim ~1x/s after scene load, then EKF needs several seconds
    # of GPS fusion before it will accept arming — poll instead of racing it.
    for i in range(1, tries + 1):
        try:
            result = fn()
            if result is False:
                raise RuntimeError(f"{what} returned False")
            projectairsim_log().info(f"{what} OK (attempt {i})")
            return
        except Exception as err:
            if i == tries:
                raise
            projectairsim_log().info(f"{what} not ready (attempt {i}): {err}")
            await asyncio.sleep(delay)


async def fly(drone):
    await until_ok("enable_api_control", drone.enable_api_control)
    await until_ok("arm", drone.arm)

    takeoff_task = await drone.takeoff_async()
    await takeoff_task
    z_after_takeoff = drone.get_ground_truth_pose()["translation"]["z"]
    projectairsim_log().info(f"takeoff complete, z={z_after_takeoff:.2f}")

    up_task = await drone.move_by_velocity_async(
        v_north=0.0, v_east=1.0, v_down=-1.0, duration=4.0
    )
    await up_task
    z_cruise = drone.get_ground_truth_pose()["translation"]["z"]
    projectairsim_log().info(f"climb complete, z={z_cruise:.2f}")
    assert z_cruise < -TAKEOFF_MIN_ALT_M, (
        f"drone did not climb: z={z_cruise:.2f} (want < {-TAKEOFF_MIN_ALT_M})"
    )

    down_task = await drone.move_by_velocity_async(
        v_north=0.0, v_east=-1.0, v_down=1.0, duration=4.0
    )
    await down_task

    land_task = await drone.land_async()
    await land_task
    z_landed = drone.get_ground_truth_pose()["translation"]["z"]
    projectairsim_log().info(f"land complete, z={z_landed:.2f}")
    assert z_landed > z_cruise + 1.0, (
        f"drone did not descend: landed z={z_landed:.2f} vs cruise z={z_cruise:.2f}"
    )

    drone.disarm()
    drone.disable_api_control()


async def main(scene, address):
    client = ProjectAirSimClient(address=address)
    try:
        client.connect()
        world = World(client, scene, delay_after_load_sec=2)
        drone = Drone(client, world, "Drone1")
        await asyncio.wait_for(fly(drone), timeout=FLIGHT_TIMEOUT_SEC)
    finally:
        client.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="scene_px4_sitl.jsonc")
    parser.add_argument("--address", default="127.0.0.1")
    args = parser.parse_args()
    try:
        asyncio.run(main(args.scene, args.address))
    except Exception as err:
        projectairsim_log().error(f"SMOKE TEST FAIL: {type(err).__name__}: {err}")
        sys.exit(1)
    projectairsim_log().info("SMOKE TEST PASS")
