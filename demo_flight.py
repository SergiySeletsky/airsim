"""Watchable 3D demo: takeoff, climb, fly a box, hover, land — PX4 SITL lockstep.

Slower and more visible than the smoke test. Run with the sim in a rendered
window so you can watch the drone move. Waits for EKF GPS fusion before arming.
"""
import argparse
import asyncio

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import projectairsim_log

log = projectairsim_log()


async def until_ok(what, fn, tries=30, delay=2.0):
    for i in range(1, tries + 1):
        try:
            if fn() is False:
                raise RuntimeError("returned False")
            log.info(f"{what} OK")
            return
        except Exception as err:
            if i == tries:
                raise
            log.info(f"{what} not ready ({i}): {err}")
            await asyncio.sleep(delay)


async def leg(drone, name, vn, ve, vd, secs):
    log.info(f"--> {name}")
    task = await drone.move_by_velocity_async(v_north=vn, v_east=ve, v_down=vd, duration=secs)
    await task
    p = drone.get_ground_truth_pose()["translation"]
    log.info(f"    at N={p['x']:.1f} E={p['y']:.1f} alt={-p['z']:.1f}m")


async def main(scene):
    client = ProjectAirSimClient()
    try:
        client.connect()
        world = World(client, scene, delay_after_load_sec=2)
        drone = Drone(client, world, "Drone1")

        await until_ok("enable_api_control", drone.enable_api_control)
        await until_ok("arm", drone.arm)

        log.info("--> takeoff")
        await (await drone.takeoff_async())

        # climb to a nice viewing altitude
        await leg(drone, "climb to ~8m", 0, 0, -1.5, 4)

        # fly a box so there's clear lateral motion to watch
        await leg(drone, "north", 3.0, 0.0, 0.0, 4)
        await leg(drone, "east", 0.0, 3.0, 0.0, 4)
        await leg(drone, "south", -3.0, 0.0, 0.0, 4)
        await leg(drone, "west", 0.0, -3.0, 0.0, 4)

        # hover a moment, then land
        await leg(drone, "hover", 0.0, 0.0, 0.0, 3)
        log.info("--> land")
        await (await drone.land_async())
        drone.disarm()
        drone.disable_api_control()
        log.info("DEMO COMPLETE — drone landed")
    finally:
        client.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="scene_px4_sitl.jsonc")
    args = parser.parse_args()
    asyncio.run(main(args.scene))
