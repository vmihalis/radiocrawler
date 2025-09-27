"""
Radiation monitoring extension for Picrawler robot
Combines robot movement with Geiger counter monitoring
"""

import time
import threading
from typing import Optional, Callable
from .picrawler import Picrawler
from .geiger_sensor import GeigerSensor


class RadiationCrawler(Picrawler):
    """Picrawler robot with integrated radiation monitoring"""

    def __init__(self, geiger_pin: int = 18, pin_list=None, init_angles=None):
        """
        Initialize radiation monitoring robot

        Args:
            geiger_pin: GPIO pin for Geiger counter input (default: 18)
            pin_list: Servo pin list (uses default if None)
            init_angles: Initial servo angles (uses default if None)
        """
        super().__init__(pin_list, init_angles)

        # Initialize Geiger sensor
        self.geiger = GeigerSensor(input_pin=geiger_pin)
        self.geiger.on_radiation_alarm = self._radiation_alarm_handler

        # Radiation monitoring state
        self.radiation_monitoring = False
        self.auto_evacuation_enabled = True
        self.radiation_log: list = []

        # Movement state for radiation response
        self._evacuating = False
        self._patrol_mode = False
        self._patrol_thread: Optional[threading.Thread] = None

    def start_radiation_monitoring(self):
        """Start monitoring radiation levels"""
        if not self.radiation_monitoring:
            self.geiger.start_monitoring()
            self.radiation_monitoring = True
            print("Radiation monitoring started")

    def stop_radiation_monitoring(self):
        """Stop monitoring radiation levels"""
        if self.radiation_monitoring:
            self.geiger.stop_monitoring()
            self.radiation_monitoring = False
            self.stop_patrol()
            print("Radiation monitoring stopped")

    def get_radiation_readings(self) -> dict:
        """Get current radiation readings"""
        readings = self.geiger.get_readings()
        readings['monitoring_active'] = self.radiation_monitoring
        readings['evacuating'] = self._evacuating
        readings['patrol_mode'] = self._patrol_mode
        return readings

    def log_radiation_reading(self):
        """Log current radiation reading with timestamp and position"""
        readings = self.geiger.get_readings()
        log_entry = {
            'timestamp': time.time(),
            'cpm': readings['cpm'],
            'cph': readings['cph'],
            'position': 'unknown',  # Could be enhanced with GPS/positioning
            'robot_state': 'evacuating' if self._evacuating else 'patrol' if self._patrol_mode else 'stationary'
        }
        self.radiation_log.append(log_entry)
        return log_entry

    def _radiation_alarm_handler(self, cpm: int):
        """Handle radiation alarm - automatically triggered on high readings"""
        print(f"⚠️  RADIATION ALARM! CPM: {cpm}")

        # Log the alarm event
        self.log_radiation_reading()

        # Automatic evacuation if enabled
        if self.auto_evacuation_enabled and not self._evacuating:
            self.emergency_evacuation()

    def emergency_evacuation(self):
        """Emergency evacuation sequence - move away from radiation source"""
        print("🚨 EMERGENCY EVACUATION INITIATED")
        self._evacuating = True
        self.stop_patrol()

        try:
            # Quick retreat sequence
            print("Moving away from radiation source...")
            self.do_action('backward', 3, 30)  # Move backward quickly
            time.sleep(0.5)

            # Turn and continue moving
            self.do_action('turn_right', 2, 30)
            time.sleep(0.5)
            self.do_action('forward', 5, 30)

            # Final position - sit down
            self.do_action('sit', 1, 50)
            print("Evacuation complete - robot in safe position")

        except Exception as e:
            print(f"Error during evacuation: {e}")
        finally:
            self._evacuating = False

    def start_patrol(self, patrol_pattern: str = 'square'):
        """Start autonomous patrol with radiation monitoring"""
        if self._patrol_mode:
            return

        self._patrol_mode = True
        self._patrol_thread = threading.Thread(
            target=self._patrol_loop,
            args=(patrol_pattern,),
            daemon=True
        )
        self._patrol_thread.start()
        print(f"Started {patrol_pattern} patrol pattern")

    def stop_patrol(self):
        """Stop autonomous patrol"""
        self._patrol_mode = False
        if self._patrol_thread:
            self._patrol_thread.join(timeout=2.0)
        print("Patrol stopped")

    def _patrol_loop(self, pattern: str):
        """Main patrol loop - runs in background thread"""
        while self._patrol_mode and not self._evacuating:
            try:
                if pattern == 'square':
                    self._patrol_square()
                elif pattern == 'random':
                    self._patrol_random()
                else:
                    self._patrol_linear()

                # Log radiation reading during patrol
                if self.radiation_monitoring:
                    self.log_radiation_reading()

                time.sleep(1)  # Brief pause between movements

            except Exception as e:
                print(f"Error in patrol loop: {e}")
                break

    def _patrol_square(self):
        """Square patrol pattern"""
        moves = ['forward', 'turn_right', 'forward', 'turn_right',
                'forward', 'turn_right', 'forward', 'turn_right']

        for move in moves:
            if not self._patrol_mode or self._evacuating:
                break
            self.do_action(move, 2, 25)
            time.sleep(1)

    def _patrol_random(self):
        """Random movement patrol pattern"""
        import random
        moves = ['forward', 'backward', 'turn_left', 'turn_right']
        move = random.choice(moves)
        steps = random.randint(1, 3)
        self.do_action(move, steps, 25)

    def _patrol_linear(self):
        """Simple back-and-forth patrol"""
        self.do_action('forward', 4, 25)
        time.sleep(1)
        self.do_action('turn_right', 4, 25)  # 180 degree turn
        time.sleep(1)

    def set_radiation_alarm_threshold(self, cpm_threshold: int):
        """Set the CPM threshold for radiation alarms"""
        self.geiger.set_alarm_threshold(cpm_threshold)
        print(f"Radiation alarm threshold set to {cpm_threshold} CPM")

    def get_radiation_log(self) -> list:
        """Get complete radiation monitoring log"""
        return self.radiation_log.copy()

    def clear_radiation_log(self):
        """Clear radiation monitoring log"""
        self.radiation_log.clear()
        print("Radiation log cleared")

    def enable_auto_evacuation(self, enabled: bool = True):
        """Enable or disable automatic evacuation on radiation alarm"""
        self.auto_evacuation_enabled = enabled
        status = "enabled" if enabled else "disabled"
        print(f"Auto-evacuation {status}")

    def shutdown(self):
        """Safe shutdown of radiation crawler"""
        print("Shutting down radiation crawler...")
        self.stop_patrol()
        self.stop_radiation_monitoring()
        print("Radiation crawler shutdown complete")