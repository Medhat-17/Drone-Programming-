# log_telemetry.py
# Requires: pip install pymavlink
import time, csv
from pymavlink import mavutil

def main():
    master = mavutil.mavlink_connection('udp:127.0.0.1:14550')
    master.wait_heartbeat()
    print("Heartbeat from system (system %u component %u)" % (master.target_system, master.target_component))
    with open('telemetry.csv', 'w', newline='') as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow(['time','lat','lon','alt'])
        while True:
            msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=5)
            if not msg:
                continue
            t = time.time()
            lat = msg.lat/1e7
            lon = msg.lon/1e7
            alt = msg.alt/1000.0
            writer.writerow([t,lat,lon,alt])
            print(t,lat,lon,alt)

if __name__ == '__main__':
    main()
