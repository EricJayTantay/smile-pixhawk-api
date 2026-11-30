"""Emergency motor stop from a second terminal.

The RC kill switch is always the primary way to stop the motors. This tool
is a backup for a second person at a keyboard: it connects first, then
waits, so pressing Enter stops the motors with no startup delay.

    smile-pixhawk-kill --sim                                  # PX4 SITL
    smile-pixhawk-kill --connect udpin://0.0.0.0:14541        # real drone through mavlink-router

On the real drone the flight script already holds the Pixhawk's USB port,
so this tool needs a second MAVLink link. See docs/kill_switch.md for the
mavlink-router setup that shares the USB link.

Enter = KILL (motors stop, the drone falls).  L + Enter = switch PX4 to Land.
"""

import argparse
import asyncio

from smile_pixhawk.link import System, start_server


async def run(address, server_port):
    server = start_server(address, server_port, "flight_logs", sysid=247)
    if server is not None:
        await asyncio.sleep(0.5)
        drone = System(mavsdk_server_address="localhost", port=server_port)
        await drone.connect()
    else:
        drone = System(port=server_port, sysid=247)
        await drone.connect(system_address=address)
    print(f"smile-pixhawk-kill: connecting to {address} ...")
    async for st in drone.core.connection_state():
        if st.is_connected:
            break
    print("Connected.\n  Enter      = KILL MOTORS (drone falls)\n  L + Enter  = PX4 Land mode\n"
          "  Ctrl+C     = quit this tool")
    loop = asyncio.get_running_loop()
    while True:
        line = (await loop.run_in_executor(None, input, "> ")).strip().lower()
        try:
            if line == "l":
                await drone.action.land()
                print("Land mode sent.")
            elif line == "":
                await drone.action.kill()
                print("KILL sent. Motors stopped.")
        except Exception as e:
            print(f"PX4 did not accept it ({e}). Use the RC kill switch.")


def main():
    ap = argparse.ArgumentParser(description="smile_pixhawk emergency stop")
    ap.add_argument("--sim", action="store_true", help="connect to PX4 SITL")
    ap.add_argument("--connect", default="udpin://0.0.0.0:14541",
                    help="MAVLink address (default: mavlink-router endpoint udpin://0.0.0.0:14541)")
    ap.add_argument("--server-port", type=int, default=50052)
    args = ap.parse_args()
    address = "udpin://0.0.0.0:14030" if args.sim else args.connect  # SITL onboard link
    try:
        asyncio.run(run(address, args.server_port))
    except (KeyboardInterrupt, EOFError):
        print("\nsmile-pixhawk-kill closed.")


if __name__ == "__main__":
    main()
