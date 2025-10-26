# teleop_takeoff.py
# Requires: pip install mavsdk
import asyncio
from mavsdk import System

async def run():
    drone = System()
    await drone.connect(system_address="udp://:14540")
    print("Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected")
            break
    print("Arming...")
    await drone.action.arm()
    print("Taking off to 5m")
    await drone.action.set_takeoff_altitude(5.0)
    await drone.action.takeoff()
    await asyncio.sleep(8)
    print("Landing...")
    await drone.action.land()
    await asyncio.sleep(5)

if __name__ == '__main__':
    asyncio.run(run())
