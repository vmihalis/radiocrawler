#!/usr/bin/env python3
"""
Radiation monitoring robot example

This script demonstrates using the RadiationCrawler to monitor radiation
levels while patrolling an area. The robot will automatically evacuate
if dangerous radiation levels are detected.

Hardware Requirements:
- Picrawler quadruped robot
- RadiationD-v1.1 (CAJOE) Geiger counter board
- Connection: Geiger counter output -> GPIO pin 18

Usage:
    python3 radiation_monitor.py [--patrol] [--pin PIN] [--threshold CPM]

Examples:
    # Basic radiation monitoring (stationary)
    python3 radiation_monitor.py

    # Monitor with square patrol pattern
    python3 radiation_monitor.py --patrol square

    # Use different GPIO pin and alarm threshold
    python3 radiation_monitor.py --pin 24 --threshold 150
"""

import sys
import time
import argparse
import signal
from picrawler import RadiationCrawler


class RadiationMonitorDemo:
    def __init__(self, geiger_pin=18, alarm_threshold=200):
        """Initialize radiation monitoring demo"""
        print("🤖 Initializing Radiation Monitoring Robot...")

        try:
            self.robot = RadiationCrawler(geiger_pin=geiger_pin)
            self.robot.set_radiation_alarm_threshold(alarm_threshold)
            self.running = True

            # Setup signal handler for clean shutdown
            signal.signal(signal.SIGINT, self._signal_handler)
            signal.signal(signal.SIGTERM, self._signal_handler)

            print(f"✅ Robot initialized successfully")
            print(f"📡 Geiger sensor on GPIO pin {geiger_pin}")
            print(f"⚠️  Alarm threshold: {alarm_threshold} CPM")

        except Exception as e:
            print(f"❌ Failed to initialize robot: {e}")
            sys.exit(1)

    def _signal_handler(self, signum, frame):
        """Handle shutdown signals"""
        print(f"\n🛑 Received signal {signum}, shutting down...")
        self.running = False

    def monitor_stationary(self):
        """Monitor radiation while stationary"""
        print("\n📊 Starting stationary radiation monitoring...")
        print("Press Ctrl+C to stop\n")

        self.robot.start_radiation_monitoring()

        try:
            while self.running:
                readings = self.robot.get_radiation_readings()

                print(f"\r☢️  CPM: {readings['cpm']:3d} | "
                      f"CPH: {readings['cph']:4d} | "
                      f"Total: {readings['total_counts']:5d} | "
                      f"Uptime: {readings['uptime_seconds']:6.1f}s", end="")

                time.sleep(1)

        except KeyboardInterrupt:
            pass
        finally:
            self._shutdown()

    def monitor_with_patrol(self, patrol_pattern='square'):
        """Monitor radiation while patrolling"""
        print(f"\n🚁 Starting radiation monitoring with {patrol_pattern} patrol...")
        print("Press Ctrl+C to stop\n")

        self.robot.start_radiation_monitoring()
        self.robot.start_patrol(patrol_pattern)

        try:
            while self.running:
                readings = self.robot.get_radiation_readings()
                status = "🚨 EVACUATING" if readings['evacuating'] else "🚁 PATROLLING"

                print(f"\r{status} | "
                      f"☢️  CPM: {readings['cpm']:3d} | "
                      f"CPH: {readings['cph']:4d} | "
                      f"Total: {readings['total_counts']:5d}", end="")

                time.sleep(1)

        except KeyboardInterrupt:
            pass
        finally:
            self._shutdown()

    def test_evacuation(self):
        """Test emergency evacuation sequence"""
        print("\n🧪 Testing emergency evacuation sequence...")

        self.robot.start_radiation_monitoring()

        print("Robot will perform evacuation in 3 seconds...")
        time.sleep(3)

        print("🚨 Triggering emergency evacuation!")
        self.robot.emergency_evacuation()

        print("✅ Evacuation test complete")
        self._shutdown()

    def interactive_mode(self):
        """Interactive control mode"""
        print("\n🎮 Interactive Radiation Monitor Mode")
        print("Commands:")
        print("  s - Start monitoring")
        print("  p - Start patrol (square)")
        print("  r - Start random patrol")
        print("  e - Test evacuation")
        print("  l - Show radiation log")
        print("  c - Clear radiation log")
        print("  t - Set alarm threshold")
        print("  q - Quit")

        try:
            while self.running:
                cmd = input("\nCommand: ").strip().lower()

                if cmd == 's':
                    if not self.robot.radiation_monitoring:
                        self.robot.start_radiation_monitoring()
                    readings = self.robot.get_radiation_readings()
                    print(f"CPM: {readings['cpm']}, CPH: {readings['cph']}")

                elif cmd == 'p':
                    self.robot.start_radiation_monitoring()
                    self.robot.start_patrol('square')
                    print("Started square patrol")

                elif cmd == 'r':
                    self.robot.start_radiation_monitoring()
                    self.robot.start_patrol('random')
                    print("Started random patrol")

                elif cmd == 'e':
                    print("Testing evacuation...")
                    self.robot.emergency_evacuation()

                elif cmd == 'l':
                    log = self.robot.get_radiation_log()
                    print(f"\n📋 Radiation Log ({len(log)} entries):")
                    for i, entry in enumerate(log[-10:]):  # Show last 10
                        timestamp = time.strftime('%H:%M:%S', time.localtime(entry['timestamp']))
                        print(f"  {i+1}. {timestamp} - CPM: {entry['cpm']}, State: {entry['robot_state']}")

                elif cmd == 'c':
                    self.robot.clear_radiation_log()

                elif cmd == 't':
                    try:
                        threshold = int(input("New alarm threshold (CPM): "))
                        self.robot.set_radiation_alarm_threshold(threshold)
                    except ValueError:
                        print("Invalid threshold value")

                elif cmd == 'q':
                    break

                else:
                    print("Unknown command")

        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            self._shutdown()

    def _shutdown(self):
        """Clean shutdown"""
        print("\n🔄 Shutting down radiation monitoring robot...")
        self.robot.shutdown()
        print("✅ Shutdown complete")


def main():
    """Main entry point"""
    parser = argparse.ArgumentParser(description='Radiation monitoring robot')
    parser.add_argument('--patrol', choices=['square', 'random', 'linear'],
                       help='Enable patrol mode with specified pattern')
    parser.add_argument('--pin', type=int, default=18,
                       help='GPIO pin for Geiger counter (default: 18)')
    parser.add_argument('--threshold', type=int, default=200,
                       help='Radiation alarm threshold in CPM (default: 200)')
    parser.add_argument('--test-evacuation', action='store_true',
                       help='Test emergency evacuation sequence')
    parser.add_argument('--interactive', action='store_true',
                       help='Run in interactive mode')

    args = parser.parse_args()

    # Initialize robot
    demo = RadiationMonitorDemo(args.pin, args.threshold)

    # Run selected mode
    if args.test_evacuation:
        demo.test_evacuation()
    elif args.interactive:
        demo.interactive_mode()
    elif args.patrol:
        demo.monitor_with_patrol(args.patrol)
    else:
        demo.monitor_stationary()


if __name__ == '__main__':
    main()