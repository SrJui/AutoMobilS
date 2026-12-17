"""Translates throttle/steering commands into PWM pulses and enforces safety stops."""
import logging
import threading
import time

from .. import config
from ..diagnostics import beat
from .modes import DriveMode
from .state import CarState, clamp

log = logging.getLogger("automobils.control")


class CarController:
    """Owns the car state and all writes to the PWM driver.

    All public methods are thread-safe; ``lock`` protects both the state and hardware access.
    Commands are only accepted from the source that matches the current mode: ``drive`` and
    ``start_timed_drive`` in MANUAL, ``autopilot_drive`` in SELF_DRIVING.
    """

    def __init__(self, pwm, state=None):
        self.pwm = pwm
        self.state = state or CarState()
        self.lock = threading.RLock()
        self._servo_timer = None
        self._last_autopilot_cmd = 0.0
        self._last_link = time.monotonic()

    def start(self):
        """Arm the ESC at neutral and start the heartbeat watchdog."""
        with self.lock:
            self.pwm.set_pulse_us(self.state.motor_channel, config.NEUTRAL_US)
            self.pwm.set_pulse_us(self.state.steering_channel, 0)
        threading.Thread(target=self._watchdog_loop, daemon=True, name="watchdog").start()

    # ------------------------------------------------------------------
    # Pulse calculation
    # ------------------------------------------------------------------
    def _steering_pulse(self):
        s = self.state
        center = clamp(int(s.steering_center_us),
                       config.STEERING_CENTER_MIN_US, config.STEERING_CENTER_MAX_US)
        percent = clamp(int(s.steering_percent), -100, 100)
        pulse = center + config.STEERING_DIRECTION * percent / 100.0 * config.STEERING_RANGE_US
        return clamp(int(pulse), config.PULSE_MIN_US, config.PULSE_MAX_US)

    def _motor_pulse(self, throttle_percent):
        throttle = clamp(int(throttle_percent), -100, 100)
        if throttle == 0:
            return config.NEUTRAL_US
        sign = -1 if self.state.inverted else 1
        pulse = config.NEUTRAL_US + sign * throttle / 100.0 * config.MOTOR_RANGE_US
        return clamp(int(pulse), config.PULSE_MIN_US, config.PULSE_MAX_US)

    # ------------------------------------------------------------------
    # Steering servo idle handling
    # ------------------------------------------------------------------
    def _cancel_servo_timer(self):
        if self._servo_timer is not None:
            self._servo_timer.cancel()
            self._servo_timer = None

    def _servo_idle(self):
        """Switch off the steering signal once nothing moves (the ESC stays at neutral)."""
        with self.lock:
            s = self.state
            if not s.is_moving() and not s.timed_drive_active:
                self.pwm.set_pulse_us(s.steering_channel, 0)

    # ------------------------------------------------------------------
    # Core control
    # ------------------------------------------------------------------
    def apply_controls(self):
        """Write throttle_percent / steering_percent to the PCA9685."""
        with self.lock:
            s = self.state
            # Manual-mode traffic light brake: block forward motion whenever a light is seen.
            # (In self-driving mode the autopilot rules decide when to stop.)
            if (s.mode == DriveMode.MANUAL and s.auto_stop_at_traffic_light
                    and s.traffic_light_detected and s.throttle_percent > 0):
                s.throttle_percent = 0
                s.status_text = "⚠️ TRAFFIC LIGHT DETECTED -> forward blocked!"

            # Obstacle brake (all modes): no driving forward when something is close in front.
            # Reversing stays possible so the car can back away.
            if self._obstacle_ahead() and s.throttle_percent > 0:
                s.throttle_percent = 0
                s.status_text = f"⚠️ OBSTACLE {s.front_distance_cm:.0f} cm ahead -> forward blocked!"

            limit = min(s.max_speed, config.SPEED_LIMIT)
            s.throttle_percent = clamp(s.throttle_percent, -limit, limit)
            motor_pulse = self._motor_pulse(s.throttle_percent)
            steering_pulse = self._steering_pulse()
            self.pwm.set_pulse_us(s.motor_channel, motor_pulse)
            self.pwm.set_pulse_us(s.steering_channel, steering_pulse)

            if s.is_moving():
                s.status_text = (f"Throttle: {s.throttle_percent}% ({motor_pulse}µs) | "
                                 f"Steering: {s.steering_percent}% ({steering_pulse}µs)")

            self._cancel_servo_timer()
            if not s.is_moving() and not s.timed_drive_active:
                self._servo_timer = threading.Timer(config.SERVO_IDLE_AFTER_S, self._servo_idle)
                self._servo_timer.daemon = True
                self._servo_timer.start()

    def _neutral(self):
        """Motor to neutral, steering off, timed drive cancelled. Caller holds the lock."""
        s = self.state
        self._cancel_servo_timer()
        s.timed_drive_active = False
        s.throttle_percent = 0
        s.steering_percent = 0
        self.pwm.set_pulse_us(s.motor_channel, config.NEUTRAL_US)
        self.pwm.set_pulse_us(s.steering_channel, 0)

    def emergency_stop(self, text=None, lockout_s=None):
        """Immediate stop: motor to neutral, steering off, back to manual mode.

        Triggered while driving manually, all driving input (WASD, timed drive, mode buttons)
        is ignored for ``EMERGENCY_LOCKOUT_S`` afterwards. Triggered in self-driving mode there
        is no lockout: manual control works immediately. ``lockout_s`` overrides this.
        """
        with self.lock:
            was_mode = self.state.mode
            if lockout_s is None:
                lockout_s = config.EMERGENCY_LOCKOUT_S if was_mode == DriveMode.MANUAL else 0.0
            if text is None:
                text = ("🛑 EMERGENCY STOP! Motor neutral, inputs locked for "
                        f"{lockout_s:.0f} s." if lockout_s > 0 else
                        "🛑 EMERGENCY STOP! Self-driving ended, manual control available.")
            self._neutral()
            self.state.mode = DriveMode.MANUAL
            if lockout_s > 0:
                self.state.lockout_until = max(self.state.lockout_until, time.time() + lockout_s)
            self.state.status_text = text
        log.warning("Emergency stop (was %s, lockout %.0f s)", was_mode.label, lockout_s)

    def end_self_driving(self, reason):
        """The autopilot gives up: stop and hand over to manual control (no lockout)."""
        with self.lock:
            if self.state.mode != DriveMode.SELF_DRIVING:
                return
            self._neutral()
            self.state.mode = DriveMode.MANUAL
            self.state.status_text = f"🛑 {reason} -> self-driving ended, manual control"
        log.warning("Self-driving ended: %s", reason)

    def is_locked_out(self):
        return self.state.lockout_remaining() > 0

    # ------------------------------------------------------------------
    # Modes
    # ------------------------------------------------------------------
    @property
    def mode(self):
        return self.state.mode

    def set_mode(self, mode):
        """Switch the drive mode. The car always stops first, so no command carries over."""
        mode = DriveMode(mode)
        with self.lock:
            if self.is_locked_out():
                log.info("Mode change to %s ignored: emergency stop lockout active", mode.label)
                return
            if self.state.mode == mode:
                return
            self._neutral()
            self.state.mode = mode
            self._last_autopilot_cmd = time.time()
            self.state.status_text = f"Mode: {mode.label}"
        log.info("Mode: %s", mode.label)

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def drive(self, throttle_percent, steering_percent):
        """Manual (WASD) command. Also counts as a heartbeat for the watchdog."""
        with self.lock:
            s = self.state
            s.last_heartbeat = time.time()
            if s.mode == DriveMode.MANUAL and not s.timed_drive_active and not self.is_locked_out():
                s.throttle_percent = clamp(int(throttle_percent), -100, 100)
                s.steering_percent = clamp(int(steering_percent), -100, 100)
                self.apply_controls()

    def autopilot_drive(self, throttle_percent, steering_percent, reason=""):
        """Command from the autopilot; ignored unless the car is in self-driving mode."""
        with self.lock:
            s = self.state
            if s.mode != DriveMode.SELF_DRIVING or self.is_locked_out():
                return
            self._last_autopilot_cmd = time.time()
            s.throttle_percent = clamp(int(throttle_percent), -100, 100)
            s.steering_percent = clamp(int(steering_percent), -100, 100)
            self.apply_controls()
            s.status_text = (f"Self-driving: {reason} | Throttle: {s.throttle_percent}% "
                             f"| Steering: {s.steering_percent}%")

    def update_settings(self, steering_channel=None, motor_channel=None, steering_center_us=None,
                        max_speed=None, inverted=None, auto_stop_at_traffic_light=None):
        """Apply calibration settings; ``None`` keeps the current value.

        Raises ValueError if steering and motor would share a channel.
        """
        with self.lock:
            s = self.state
            new_steering = clamp(int(_or(steering_channel, s.steering_channel)), 0, config.MAX_PCA_CHANNEL)
            new_motor = clamp(int(_or(motor_channel, s.motor_channel)), 0, config.MAX_PCA_CHANNEL)
            if new_steering == new_motor:
                raise ValueError("Steering and motor channel must be different")

            # Channel change: switch off the old channels, put the motor on the new one to neutral
            if (new_steering, new_motor) != (s.steering_channel, s.motor_channel):
                self.emergency_stop("Channels changed -> neutral", lockout_s=0)
                self.pwm.set_pulse_us(s.steering_channel, 0)
                self.pwm.set_pulse_us(s.motor_channel, 0)
                s.steering_channel, s.motor_channel = new_steering, new_motor
                self.pwm.set_pulse_us(new_motor, config.NEUTRAL_US)

            s.steering_center_us = clamp(int(_or(steering_center_us, s.steering_center_us)),
                                         config.STEERING_CENTER_MIN_US, config.STEERING_CENTER_MAX_US)
            s.max_speed = clamp(int(_or(max_speed, s.max_speed)), config.MIN_MAX_SPEED, config.SPEED_LIMIT)
            s.inverted = bool(_or(inverted, s.inverted))
            s.auto_stop_at_traffic_light = bool(
                _or(auto_stop_at_traffic_light, s.auto_stop_at_traffic_light))

    # ------------------------------------------------------------------
    # Timed drive (manual mode only)
    # ------------------------------------------------------------------
    def start_timed_drive(self, speed=None, duration_s=config.TIMED_DRIVE_DEFAULT_S):
        """Start driving forward for a fixed time in a background thread.

        Raises RuntimeError if not in manual mode or a timed drive is already running.
        """
        with self.lock:
            if self.is_locked_out():
                raise RuntimeError("Emergency stop lockout active")
            if self.state.mode != DriveMode.MANUAL:
                raise RuntimeError("Timed drive is only available in manual mode")
            if self.state.timed_drive_active:
                raise RuntimeError("Timed drive already running")
            speed = clamp(int(_or(speed, self.state.max_speed)), 0, self.state.max_speed)
            duration_s = clamp(float(duration_s), config.TIMED_DRIVE_MIN_S, config.TIMED_DRIVE_MAX_S)
        threading.Thread(target=self._timed_drive, args=(speed, duration_s),
                         daemon=True, name="timed-drive").start()

    def _timed_drive(self, speed, duration_s):
        with self.lock:
            if self.state.timed_drive_active:
                return
            self.state.timed_drive_active = True
            self._cancel_servo_timer()

        end_text = f"Timed drive finished (neutral {config.NEUTRAL_US} µs)"
        end = time.time() + duration_s
        while time.time() < end:
            with self.lock:
                s = self.state
                if not s.timed_drive_active:
                    return  # emergency stop / mode change already took care of everything
                if s.auto_stop_at_traffic_light and s.traffic_light_detected:
                    end_text = "⚠️ TRAFFIC LIGHT -> automatic stop!"
                    break
                if self._link_age() > config.LINK_TIMEOUT_S:
                    end_text = "⚠️ No connection to the PC -> automatic stop!"
                    break
                if self._obstacle_ahead():
                    end_text = f"⚠️ OBSTACLE {s.front_distance_cm:.0f} cm ahead -> automatic stop!"
                    break
                s.throttle_percent = speed
                self.apply_controls()
            time.sleep(config.TIMED_DRIVE_TICK_S)

        with self.lock:
            s = self.state
            if s.timed_drive_active:
                s.timed_drive_active = False
                s.throttle_percent = 0
                self.apply_controls()
                s.status_text = end_text

    # ------------------------------------------------------------------
    # Watchdog & sensor input
    # ------------------------------------------------------------------
    def _watchdog_loop(self):
        """Stop the car when the browser stops sending heartbeats in WASD mode, announce the
        end of an emergency stop lockout and check that the PCA9685 was not reset.

        Errors are logged and the loop keeps running: this thread is a safety net."""
        was_locked = False
        next_pwm_check = 0.0
        while True:
            time.sleep(config.WATCHDOG_INTERVAL_S)
            beat("watchdog")
            try:
                with self.lock:
                    s = self.state
                    now = time.time()
                    locked = self.is_locked_out()
                    if was_locked and not locked:
                        s.status_text = "Emergency stop released -> inputs accepted again"
                        log.info("Emergency stop lockout over, inputs accepted again")
                    was_locked = locked
                    if (s.mode == DriveMode.MANUAL and not s.timed_drive_active and s.is_moving()
                            and now - s.last_heartbeat > config.HEARTBEAT_TIMEOUT_S):
                        s.throttle_percent = 0
                        s.steering_percent = 0
                        self.apply_controls()
                        s.status_text = "Auto stop (key released / timeout)"
                    if (s.mode == DriveMode.SELF_DRIVING and s.is_moving()
                            and now - self._last_autopilot_cmd > config.AUTOPILOT_COMMAND_TIMEOUT_S):
                        s.throttle_percent = 0
                        s.steering_percent = 0
                        self.apply_controls()
                        s.status_text = "⚠️ Autopilot not responding -> stop"
                        log.error("Autopilot sent no command for %.1f s -> motor neutral",
                                  now - self._last_autopilot_cmd)
                    if (s.mode == DriveMode.SELF_DRIVING
                            and self._link_age() > config.LINK_LOST_S):
                        self.end_self_driving("No connection to the PC")
                    if now >= next_pwm_check and hasattr(self.pwm, "check"):
                        next_pwm_check = now + config.PWM_CHECK_INTERVAL_S
                        if not self.pwm.check():
                            s.status_text = "⚠️ PCA9685 (I2C) not responding - check wiring/power"
            except Exception:
                log.exception("Watchdog error (continuing)")

    def link_seen(self):
        """Called for every request from the PC."""
        self._last_link = time.monotonic()

    def _link_age(self):
        return time.monotonic() - self._last_link

    def set_vision(self, traffic_light_detected, fps):
        """Called with the PC's detection result for every processed frame."""
        with self.lock:
            self.state.traffic_light_detected = traffic_light_detected
            self.state.fps = round(fps, 1)

    def set_front_distance(self, distance_cm):
        """Called by the serial distance link with every filtered front distance reading (cm)."""
        with self.lock:
            s = self.state
            s.front_distance_cm = distance_cm
            s.front_distance_time = time.time()
            if distance_cm < config.OBSTACLE_STOP_CM:
                newly_blocked = not s.obstacle_blocked
                s.obstacle_blocked = True
                if newly_blocked and s.throttle_percent > 0:
                    self.apply_controls()  # brake now, not at the next command
            elif distance_cm > config.OBSTACLE_RELEASE_CM:
                s.obstacle_blocked = False

    def _obstacle_ahead(self):
        """True if a fresh distance reading says something is too close in front."""
        s = self.state
        return s.obstacle_blocked and s.fresh_front_distance() is not None

    def snapshot(self):
        with self.lock:
            data = self.state.to_dict()
            data["car_time"] = time.monotonic()  # the PC sends it back with its commands
            data["i2c_errors"] = getattr(self.pwm, "error_count", 0)
            data["pca_resets"] = getattr(self.pwm, "reset_count", 0)
            return data


def _or(value, default):
    return default if value is None else value
