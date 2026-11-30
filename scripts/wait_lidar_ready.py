#!/usr/bin/env python3
"""Wait until the VLP-16 is at speed with its lasers on, then exit (the launch starts GLIM after it).

Why: GLIM's LOOSE initialization estimates the IMU state (gravity, velocity, accelerometer bias) from
the LiDAR odometry of its first second. On Jo the host watchdog (jo-zotac host/jo-lidar-watchdog.py)
keeps the idle sensor at 300 rpm with the lasers off and switches it to the driver's rpm with the
lasers on only once a velodyne_driver_node runs, and the motor takes seconds to reach speed. A GLIM
started together with the driver initialized on empty or half-turn scans: in the 2026-11-30 field
bag 20261130_134042 GLIM began with an accelerometer bias of 5.8 m/s^2, fell behind and diverged
(kilometres) on the first spin in place. A GLIM started with the sensor already spinning had a bias
under 0.2 m/s^2.

Ready = lasers on and the measured rpm within --tolerance of the commanded rpm (the sensor's own
settings, so the driver's rpm is not hard-coded) for --stable seconds, then --settle seconds for full
scans to reach GLIM. Plain HTTP to the sensor's web API (GET /cgi/status.json, /cgi/settings.json),
no ROS: it adds no DDS participant. If the sensor can't be read within --timeout seconds, it exits 0
with a warning so GLIM still starts (the motor is at speed long before that).
"""
import argparse
import json
import sys
import time
import urllib.request

TAG = '[wait_lidar_ready]'


def log(msg):
    print(f'{TAG} {msg}', flush=True)


def get(ip, name, timeout):
    with urllib.request.urlopen(f'http://{ip}/cgi/{name}.json', timeout=timeout) as r:
        return json.load(r)


def read_state(ip, timeout):
    """(measured rpm, commanded rpm, lasers on)."""
    status = get(ip, 'status', timeout)
    settings = get(ip, 'settings', timeout)
    laser = status.get('laser')
    laser = laser.get('state') if isinstance(laser, dict) else laser
    if laser is None:
        laser = settings.get('laser')
    return float(status['motor']['rpm']), float(settings['rpm']), str(laser).lower() == 'on'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--ip', default='192.168.1.201')
    ap.add_argument('--tolerance', type=float, default=0.03, help='rpm tolerance, fraction of the commanded rpm')
    ap.add_argument('--stable', type=float, default=2.0, help='seconds the sensor must stay ready')
    ap.add_argument('--settle', type=float, default=1.0, help='extra seconds after ready (full scans)')
    ap.add_argument('--timeout', type=float, default=60.0, help='give up (exit 0, warning) after this')
    ap.add_argument('--period', type=float, default=0.5)
    args = ap.parse_args()

    start = time.monotonic()
    ready_since = None
    last_report = 0.0
    last_error = None
    while True:
        now = time.monotonic()
        if now - start > args.timeout:
            log(f'WARNING: VLP-16 not confirmed ready after {args.timeout:.0f} s '
                f'({last_error or "not at speed"}): starting GLIM anyway')
            return 0
        try:
            rpm, target, laser = read_state(args.ip, timeout=1.0)
            last_error = None
            ok = laser and target > 0 and abs(rpm - target) <= args.tolerance * target
            if ok:
                ready_since = ready_since or now
                if now - ready_since >= args.stable:
                    time.sleep(args.settle)
                    log(f'VLP-16 ready: {rpm:.0f}/{target:.0f} rpm, lasers on '
                        f'(waited {time.monotonic() - start:.1f} s): starting GLIM')
                    return 0
            else:
                ready_since = None
            if now - last_report >= 2.0:
                log(f'waiting for the VLP-16: {rpm:.0f}/{target:.0f} rpm, lasers {"on" if laser else "off"}')
                last_report = now
        except Exception as e:  # unreachable, booting, unexpected JSON
            last_error = f'{type(e).__name__}: {e}'
            ready_since = None
            if now - last_report >= 2.0:
                log(f'waiting for the VLP-16 web API at {args.ip}: {last_error}')
                last_report = now
        time.sleep(args.period)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:  # launch shutting down: exit non-zero so the launch doesn't start GLIM
        sys.exit(130)
