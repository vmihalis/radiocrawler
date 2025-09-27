"""
Geiger counter sensor interface for Raspberry Pi
Compatible with RadiationD-v1.1 (CAJOE) Geiger counter board
"""

import time
import threading
from typing import Callable, Optional
try:
    import RPi.GPIO as GPIO
except ImportError:
    print("Warning: RPi.GPIO not available. Geiger sensor will not function on non-Pi systems.")
    GPIO = None


class GeigerSensor:
    """Interface for RadiationD-v1.1 Geiger counter on Raspberry Pi"""

    def __init__(self, input_pin: int = 18, log_period: int = 15):
        """
        Initialize Geiger sensor

        Args:
            input_pin: GPIO pin connected to Geiger counter output (default: 18)
            log_period: Period in seconds for CPM calculations (default: 15)
        """
        self.input_pin = input_pin
        self.log_period = log_period

        # Counters
        self.counts = 0
        self.total_counts = 0
        self.cpm = 0
        self.cph = 0

        # Timing
        self.start_time = time.time()
        self.last_log_time = time.time()

        # Threading
        self._running = False
        self._monitor_thread = None
        self._lock = threading.Lock()

        # Callbacks
        self.on_radiation_alarm: Optional[Callable[[int], None]] = None
        self.alarm_threshold = 200  # CPM threshold for alarm

        # GPIO setup
        if GPIO:
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(self.input_pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def _pulse_detected(self, channel):
        """GPIO interrupt callback for radiation pulse detection"""
        with self._lock:
            self.counts += 1
            self.total_counts += 1

    def start_monitoring(self):
        """Start radiation monitoring in background thread"""
        if not GPIO:
            raise RuntimeError("GPIO not available - cannot start monitoring")

        if self._running:
            return

        self._running = True

        # Setup interrupt
        GPIO.add_event_detect(self.input_pin, GPIO.FALLING,
                            callback=self._pulse_detected, bouncetime=1)

        # Start monitoring thread
        self._monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._monitor_thread.start()

    def stop_monitoring(self):
        """Stop radiation monitoring"""
        self._running = False

        if GPIO:
            GPIO.remove_event_detect(self.input_pin)

        if self._monitor_thread:
            self._monitor_thread.join(timeout=1.0)

    def _monitor_loop(self):
        """Background monitoring loop for CPM calculations"""
        while self._running:
            current_time = time.time()

            if current_time - self.last_log_time >= self.log_period:
                with self._lock:
                    # Calculate CPM based on current period
                    time_elapsed = current_time - self.last_log_time
                    self.cpm = int((60.0 * self.counts) / time_elapsed)

                    # Calculate CPH based on total time
                    total_time = current_time - self.start_time
                    if total_time > 0:
                        self.cph = int((3600.0 * self.total_counts) / total_time)

                    # Reset period counter
                    self.counts = 0
                    self.last_log_time = current_time

                # Check for alarm condition
                if self.cpm >= self.alarm_threshold and self.on_radiation_alarm:
                    self.on_radiation_alarm(self.cpm)

            time.sleep(0.1)

    def get_readings(self) -> dict:
        """Get current radiation readings"""
        with self._lock:
            return {
                'cpm': self.cpm,
                'cph': self.cph,
                'total_counts': self.total_counts,
                'uptime_seconds': time.time() - self.start_time
            }

    def reset_counters(self):
        """Reset all counters and restart timing"""
        with self._lock:
            self.counts = 0
            self.total_counts = 0
            self.cpm = 0
            self.cph = 0
            self.start_time = time.time()
            self.last_log_time = time.time()

    def set_alarm_threshold(self, threshold: int):
        """Set CPM threshold for radiation alarm"""
        self.alarm_threshold = threshold

    def __enter__(self):
        self.start_monitoring()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.stop_monitoring()
        if GPIO:
            GPIO.cleanup(self.input_pin)