"""Decision logic of the B2 motion bridge (scripts/b2_motion_bridge.py): Nav2's /cmd_vel to B2 SportClient
Move / StopMove, failing closed. Pure: no ROS, no SDK, no clock of its own, so every rule is testable.

States
    NO_CONTROLLER  no fresh remote-controller state: nothing is ever sent, enabling is refused
    DISABLED       controller state fresh, waiting for an explicit operator enable
    ENABLED        fresh /cmd_vel (newer than the enable) becomes Move; a stale one one StopMove, then silence
    TAKEN_OVER     a stick moved or a key was pressed: one StopMove if the bridge was moving, then nothing
                   at all (zeros would fight the operator). Latched: re-enable needs a new enable after the
                   controller has been idle for `idle_before_enable` seconds.

Takeover is decided from the controller state the robot reports, not from the robot's behaviour: whether the
B2 itself gives its remote priority over SportClient Move is NOT verified (docs/FIRST_MOTION.md).
"""
from dataclasses import dataclass, field
import math
import struct

from .motion import Command

NO_CONTROLLER, DISABLED, ENABLED, TAKEN_OVER = 'NO_CONTROLLER', 'DISABLED', 'ENABLED', 'TAKEN_OVER'

# motion.Command.validate's prototype limits: a bridge may be set slower, never faster
MAX_LINEAR, MAX_YAW = 0.5, 0.8


def parse_wireless_remote(data):
    """(lx, ly, rx, ry, keys) from LowState_.wireless_remote (40 bytes), as unitree_sdk2_python's
    example/wireless_controller/wireless_controller.py decodes it: buttons in bytes 2 and 3, little-endian
    float32 sticks lx at 4, rx at 8, ry at 12, ly at 20 (16 is an unused L2 placeholder)."""
    data = bytes(bytearray(data))
    if len(data) < 24:
        raise ValueError(f'wireless_remote has {len(data)} bytes, expected 40')
    lx, rx, ry = struct.unpack_from('<3f', data, 4)
    (ly,) = struct.unpack_from('<f', data, 20)
    return lx, ly, rx, ry, data[2] | data[3] << 8


def clamp(vx, vy, wz, max_linear=MAX_LINEAR, max_yaw=MAX_YAW):
    """The command within the limits, direction kept; None if any value is not a finite number."""
    try:
        values = [float(v) for v in (vx, vy, wz)]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    vx, vy, wz = values
    max_linear, max_yaw = min(max_linear, MAX_LINEAR), min(max_yaw, MAX_YAW)
    speed = math.hypot(vx, vy)
    if speed > max_linear:
        vx, vy = vx * max_linear / speed, vy * max_linear / speed
    return vx, vy, max(-max_yaw, min(max_yaw, wz))


@dataclass
class Settings:
    enable_freshness: float = 0.5     # controller state at most this old to accept an enable
    run_freshness: float = 0.2        # ... and to keep moving (motion.B2SdkTransport refuses 0.25 s; margin)
    cmd_timeout: float = 0.3          # a /cmd_vel older than this is stale: one StopMove
    deadband: float = 0.1             # stick deflection that counts as the operator taking over
    idle_before_enable: float = 2.0   # controller idle this long before a re-enable after a takeover
    max_linear: float = MAX_LINEAR
    max_yaw: float = MAX_YAW
    dt: float = 0.05                  # command period, for motion.Command.validate (0 < dt <= 0.2)
    # Localization gate (scripts/b2_motion_bridge.py turns it on): enable only while the dashboard bridge
    # reports VALID localization, at most localization_timeout old; leaving VALID disables (a new enable needed)
    require_localization: bool = False
    localization_timeout: float = 1.0


@dataclass
class MotionBridgeLogic:
    """Feed it inputs with timestamps (seconds, one monotonic clock), call `tick(now)` at the command rate;
    each call returns the actions to carry out: ('move', Command), ('stop', Command), ('takeover', reason),
    ('state', new_state, why). The caller sends moves and stops through motion.B2SdkTransport and reports
    a failed send with `fault`."""
    settings: Settings = field(default_factory=Settings)
    state: str = NO_CONTROLLER
    moving: bool = False              # a Move went out since the last StopMove
    controller_stamp: float = None
    active_stamp: float = None        # last time a stick was out of the deadband or a key was down
    cmd: tuple = None
    cmd_stamp: float = None
    enabled_at: float = None
    controller_active: bool = False   # the latest controller state had a stick out or a key down
    _stale_stopped: bool = False
    loc_valid: bool = False           # the latest localization state was VALID
    loc_stamp: float = None           # when it arrived
    loc_reason: str = 'no localization state yet'

    # --- inputs ---------------------------------------------------------------------------------
    def on_controller(self, lx, ly, rx, ry, keys, now):
        """Controller state from the robot. Returns actions (a takeover is decided here, at once)."""
        self.controller_stamp = now
        active = keys != 0 or any(abs(v) > self.settings.deadband for v in (lx, ly, rx, ry)
                                  if isinstance(v, (int, float)) and math.isfinite(v))
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (lx, ly, rx, ry)):
            active = True  # garbage from the remote counts as the operator, never as idle
        actions = []
        self.controller_active = active
        if active:
            self.active_stamp = now
            if self.state == ENABLED:
                actions += self._stop_if_moving()
                actions += self._set(TAKEN_OVER, 'remote controller used')
                actions.append(('takeover', 'remote controller used'))
        elif self.state == NO_CONTROLLER:
            actions += self._set(DISABLED, 'controller state received')
        return actions

    def on_cmd(self, vx, vy, wz, now):
        """A /cmd_vel. Non-finite values are dropped (they do not refresh the command)."""
        clamped = clamp(vx, vy, wz, self.settings.max_linear, self.settings.max_yaw)
        if clamped is None:
            return []
        self.cmd, self.cmd_stamp, self._stale_stopped = clamped, now, False
        return []

    def on_localization(self, valid, reason, now):
        """The dashboard bridge's localization state: VALID or not, with its reason."""
        self.loc_valid, self.loc_stamp, self.loc_reason = bool(valid), now, str(reason)
        if self.settings.require_localization and not self.loc_valid and self.state == ENABLED:
            return self._stop_if_moving() + self._set(DISABLED, f'localization {self.loc_reason}')
        return []

    def localization_ok(self, now):
        if not self.settings.require_localization:
            return True, ''
        if self.loc_stamp is None or now - self.loc_stamp > self.settings.localization_timeout:
            return False, 'localization state missing or stale'
        if not self.loc_valid:
            return False, f'localization {self.loc_reason}'
        return True, ''

    def on_enable(self, enable, now):
        """The operator's enable (True) or disable (False)."""
        if not enable:
            actions = self._stop_if_moving()
            if self.state in (ENABLED, TAKEN_OVER):
                actions += self._set(DISABLED, 'operator disabled')
            return actions
        loc_ok, why = self.localization_ok(now)
        if not loc_ok:
            return [('state', self.state, f'enable refused: {why}')]
        if not self._fresh(now, self.settings.enable_freshness):
            return self._set(NO_CONTROLLER, 'enable refused: no fresh controller state')
        idle_since = now - self.active_stamp if self.active_stamp is not None else math.inf
        if self.state == TAKEN_OVER and idle_since < self.settings.idle_before_enable:
            return [('state', self.state, f'enable refused: controller used {idle_since:.1f} s ago '
                     f'(needs {self.settings.idle_before_enable:.0f} s idle)')]
        if self.controller_active:
            return [('state', self.state, 'enable refused: controller in use')]
        if self.state == ENABLED:
            return []
        self.enabled_at = now
        return self._set(ENABLED, 'operator enabled')

    def fault(self, now, why):
        """A send failed (motion.B2SdkTransport already sent StopMove): stop driving until enabled again."""
        self.moving = False
        return self._set(DISABLED, f'send failed: {why}')

    # --- clock ----------------------------------------------------------------------------------
    def tick(self, now):
        if self.state == TAKEN_OVER:
            return []  # nothing at all, not even zeros
        if not self._fresh(now, self.settings.run_freshness):
            actions = self._stop_if_moving()
            if self.state != NO_CONTROLLER:
                actions += self._set(NO_CONTROLLER, 'controller state stale')
            return actions
        if self.state != ENABLED:
            return []
        loc_ok, why = self.localization_ok(now)
        if not loc_ok:
            return self._stop_if_moving() + self._set(DISABLED, why)
        fresh = (self.cmd is not None and self.cmd_stamp is not None and self.cmd_stamp > self.enabled_at
                 and now - self.cmd_stamp <= self.settings.cmd_timeout)
        if not fresh:
            if self.moving and not self._stale_stopped:
                self._stale_stopped = True
                return self._stop_if_moving()
            return []
        command = Command(*self.cmd, self.settings.dt, 'Move')
        command.validate()
        self.moving = True
        return [('move', command)]

    def shutdown(self):
        """On exit: a StopMove if the bridge had been moving, else nothing."""
        actions = self._stop_if_moving()
        if self.state != NO_CONTROLLER:
            actions += self._set(DISABLED, 'bridge shutting down')
        return actions

    # --- helpers ----------------------------------------------------------------------------------
    def controller_age(self, now):
        return math.inf if self.controller_stamp is None else now - self.controller_stamp

    def _fresh(self, now, limit):
        return self.controller_age(now) <= limit

    def _stop_if_moving(self):
        if not self.moving:
            return []
        self.moving = False
        return [('stop', Command(0.0, 0.0, 0.0, self.settings.dt, 'StopMove'))]

    def _set(self, state, why):
        if state == self.state:
            return []
        self.state = state
        return [('state', state, why)]
