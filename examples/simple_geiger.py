#!/usr/bin/env python3
"""
Simple Geiger counter interface example

Basic example showing how to use the GeigerSensor class
without robot integration.

Hardware Requirements:
- RadiationD-v1.1 (CAJOE) Geiger counter board
- Connection: Geiger counter output -> GPIO pin 18 (or specify with --pin)

Usage:
    python3 simple_geiger.py [--pin PIN] [--duration SECONDS]
"""

import sys
import time
import argparse
import signal
from picrawler import GeigerSensor


def main():
    parser = argparse.ArgumentParser(description='Simple Geiger counter monitoring')
    parser.add_argument('--pin', type=int, default=18,
                       help='GPIO pin for Geiger counter (default: 18)')
    parser.add_argument('--duration', type=int, default=0,
                       help='Monitoring duration in seconds (0 = indefinite)')
    parser.add_argument('--threshold', type=int, default=200,
                       help='Alarm threshold in CPM (default: 200)')

    args = parser.parse_args()

    print(f"🔬 Simple Geiger Counter Monitor")
    print(f"📡 GPIO Pin: {args.pin}")
    print(f"⚠️  Alarm Threshold: {args.threshold} CPM")
    print(f"⏱️  Duration: {'Indefinite' if args.duration == 0 else f'{args.duration}s'}")
    print("Press Ctrl+C to stop\n")

    # Alarm callback
    def radiation_alarm(cpm):
        print(f"\n🚨 RADIATION ALARM! CPM: {cpm}")

    running = True

    def signal_handler(signum, frame):
        nonlocal running
        print(f"\n🛑 Received signal {signum}, stopping...")
        running = False

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        # Initialize and start monitoring
        with GeigerSensor(input_pin=args.pin) as geiger:
            geiger.set_alarm_threshold(args.threshold)
            geiger.on_radiation_alarm = radiation_alarm

            start_time = time.time()

            while running:
                readings = geiger.get_readings()

                # Check duration limit
                if args.duration > 0 and (time.time() - start_time) >= args.duration:
                    break

                print(f"\r☢️  CPM: {readings['cpm']:3d} | "
                      f"CPH: {readings['cph']:4d} | "
                      f"Total: {readings['total_counts']:5d} | "
                      f"Uptime: {readings['uptime_seconds']:6.1f}s", end="")

                time.sleep(1)

        print(f"\n✅ Monitoring complete")

    except Exception as e:
        print(f"\n❌ Error: {e}")
        sys.exit(1)


if __name__ == '__main__':
    main()