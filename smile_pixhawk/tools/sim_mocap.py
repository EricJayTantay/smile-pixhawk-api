"""Fake motion capture for PX4 SITL.

The real drone gets its position from OptiTrack, not GPS. This tool makes the
simulator behave the same way: it reads the simulator's true position and
sends it to PX4 as a vision (mocap) position, while GPS is switched off.

    python3 -m smile_pixhawk.tools.sim_mocap --setup   # once: switch SITL to mocap params, then restart SITL
    python3 -m smile_pixhawk.tools.sim_mocap           # every session: leave running while you fly

Stop it mid-flight (Ctrl+C) to see what smile_pixhawk does when mocap is lost.
"""

import argparse
import asyncio
import math
import time

from smile_pixhawk.link import _imp, _pkg, System, start_server

_mocap = _imp(_pkg + ".mocap")

MOCAP_PARAMS = {  # same idea as the real drone: vision position, no GPS
    "EKF2_GPS_CTRL": 0,
    "EKF2_EV_CTRL": 3,       # horizontal + vertical position from vision (yaw from the compass)
    "EKF2_HGT_REF": 3,       # height reference = vision
    "EKF2_EV_DELAY": 0.0,
    "EKF2_EVP_NOISE": 0.02,
    "COM_ARM_WO_GPS": 1,
}


async def run(address, server_port, setup):
    server = start_server(address, server_port, "flight_logs", sysid=246)
    if server is not None:
        await asyncio.sleep(0.5)
        drone = System(mavsdk_server_address="localhost", port=server_port)
        await drone.connect()
    else:
        drone = System(port=server_port, sysid=246)
        await drone.connect(system_address=address)
    print(f"sim_mocap: waiting for PX4 on {address} ...")
    async for st in drone.core.connection_state():
        if st.is_connected:
            break

    if setup:
        for name, value in MOCAP_PARAMS.items():
            if isinstance(value, int):
                await drone.param.set_param_int(name, value)
            else:
                await drone.param.set_param_float(name, value)
            print(f"  set {name} = {value}")
        print("Done. Restart SITL so the estimator picks these up, then run this tool "
              "again without --setup.")
        return

    await drone.telemetry.set_rate_ground_truth(50.0)
    origin = None
    yaw = 0.0

    async def watch_yaw():
        nonlocal yaw
        while True:
            try:
                async for att in drone.telemetry.attitude_euler():
                    yaw = math.radians(att.yaw_deg)
            except Exception:
                await asyncio.sleep(0.5)

    asyncio.ensure_future(watch_yaw())
    sent = 0
    last_print = time.monotonic()
    nan_cov = _mocap.Covariance([float("nan")])
    async for gt in drone.telemetry.ground_truth():
        lat, lon, alt = gt.latitude_deg, gt.longitude_deg, gt.absolute_altitude_m
        if origin is None:
            origin = (lat, lon, alt)
            print("sim_mocap: streaming fake mocap to PX4 (Ctrl+C to stop = mocap lost)")
        lat0, lon0, alt0 = origin
        n = math.radians(lat - lat0) * 6378137.0
        e = math.radians(lon - lon0) * 6378137.0 * math.cos(math.radians(lat0))
        d = -(alt - alt0)
        est = _mocap.VisionPositionEstimate(
            0, _mocap.PositionBody(n, e, d), _mocap.AngleBody(0.0, 0.0, yaw), nan_cov, 0)
        await drone.mocap.set_vision_position_estimate(est)
        sent += 1
        if time.monotonic() - last_print > 10:
            print(f"  sent {sent} poses, at n={n:+.2f} e={e:+.2f} d={d:+.2f}")
            last_print = time.monotonic()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--connect", default="udpin://0.0.0.0:14550",
                    help="PX4 SITL ground-station link (default udpin://0.0.0.0:14550)")
    ap.add_argument("--server-port", type=int, default=50053)
    ap.add_argument("--setup", action="store_true", help="write the mocap parameters once")
    args = ap.parse_args()
    try:
        asyncio.run(run(args.connect, args.server_port, args.setup))
    except KeyboardInterrupt:
        print("\nsim_mocap stopped: PX4 no longer gets a position.")


if __name__ == "__main__":
    main()
