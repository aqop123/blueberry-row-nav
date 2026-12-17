"""Pure motion arbitration logic with single-axis and switch safety."""

import math

from blueberry_navigation_interfaces.msg import MotionCommand

SAFETY = MotionCommand.SAFETY
MANUAL = MotionCommand.MANUAL
ROW_NAV = MotionCommand.ROW_NAV
GLOBAL_AISLE = MotionCommand.GLOBAL_AISLE
IDLE = 255

SOURCE_NAMES = {
    SAFETY: 'SAFETY',
    MANUAL: 'MANUAL',
    ROW_NAV: 'ROW_NAV',
    GLOBAL_AISLE: 'GLOBAL_AISLE',
    IDLE: 'IDLE',
}

AXIS_NAMES = {0: 'X', 1: 'Y', 2: 'Z'}


def source_name(source: int) -> str:
    return SOURCE_NAMES.get(int(source), f'UNKNOWN({source})')


class MotionArbiter:
    """Decides the single twist sent to the base controller.

    All times are monotonic seconds.  Commands are plain ``(vx, vy, wz)``
    tuples so the class can be unit tested without ROS.
    """

    def __init__(self, command_timeout: float = 0.25,
                 axis_epsilon: float = 1e-5,
                 switch_zero_cycles: int = 2,
                 feedback_epsilon: float = 0.01,
                 switch_timeout: float = 3.0):
        self.command_timeout = float(command_timeout)
        self.axis_epsilon = float(axis_epsilon)
        self.switch_zero_cycles = max(1, int(switch_zero_cycles))
        self.feedback_epsilon = float(feedback_epsilon)
        self.switch_timeout = float(switch_timeout)
        if not math.isfinite(self.switch_timeout) \
                or self.switch_timeout <= 0.0:
            raise ValueError('switch_timeout must be a finite value > 0')

        self.active_source = IDLE
        self.pending_source = None
        self.active_axis = None
        self.pending_axis = None
        self.safety_latched = False
        self.safety_reason = ''
        self.command = (0.0, 0.0, 0.0)
        self.last_command_time = None
        self.zero_cycles = 0
        self.axis_zero_cycles = 0
        self.switch_started = None
        self.pending_axis_started = None
        self.rejected_commands = 0

    # ------------------------------------------------------------- selection
    def select_source(self, source: int, now: float):
        """Request a control source; returns (accepted, message)."""
        source = int(source)
        if source not in (MANUAL, ROW_NAV, GLOBAL_AISLE, IDLE):
            return False, f'invalid source {source}'
        if self.safety_latched:
            return False, 'safety stop latched; clear it first'
        if self.pending_source == source:
            return True, (
                f'switch to {source_name(source)} already pending')
        if source == self.active_source and self.pending_source is None:
            return True, f'already on {source_name(source)}'
        if source == IDLE:
            self._activate(IDLE)
            return True, 'switched to IDLE'
        self.pending_source = source
        self.zero_cycles = 0
        self.command = (0.0, 0.0, 0.0)
        self.last_command_time = None
        self.switch_started = float(now)
        self.pending_axis = None
        self.axis_zero_cycles = 0
        self.pending_axis_started = None
        return True, (
            f'switch to {source_name(source)} pending zero velocity')

    # ---------------------------------------------------------------- safety
    def latch_safety(self, reason: str = 'safety command'):
        self.safety_latched = True
        self.safety_reason = reason
        self.pending_source = None
        self.pending_axis = None
        self.active_axis = None
        self.command = (0.0, 0.0, 0.0)
        self.last_command_time = None
        self.zero_cycles = 0
        self.axis_zero_cycles = 0
        self.switch_started = None
        self.pending_axis_started = None

    def clear_safety(self):
        if not self.safety_latched:
            return True, 'safety stop was not latched'
        self.safety_latched = False
        self.safety_reason = ''
        self.pending_source = None
        self.pending_axis = None
        self._activate(IDLE)
        return True, 'safety stop cleared; source is IDLE'

    # ---------------------------------------------------------------- inputs
    def submit(self, source: int, twist, now: float):
        """Offer a command.  Returns (accepted, reason)."""
        source = int(source)
        command = (float(twist[0]), float(twist[1]), float(twist[2]))
        if source == SAFETY:
            self.latch_safety('safety twist')
            return False, 'safety commands latch a stop'

        if not all(math.isfinite(value) for value in command):
            self.rejected_commands += 1
            self.command = (0.0, 0.0, 0.0)
            self.last_command_time = None
            return False, 'command contains non-finite value'

        if not self.is_single_axis(command):
            self.rejected_commands += 1
            self.command = (0.0, 0.0, 0.0)
            self.last_command_time = None
            return False, 'more than one non-zero axis'

        if self.safety_latched:
            return False, 'safety stop latched'
        if source == MANUAL and self.active_source != MANUAL:
            # MANUAL has priority over the autonomous sources and preempts
            # them through the same zero-velocity switch handshake.
            if self.pending_source != MANUAL:
                self.pending_source = MANUAL
                self.zero_cycles = 0
                self.command = (0.0, 0.0, 0.0)
                self.last_command_time = None
                self.switch_started = float(now)
                self.pending_axis = None
                self.axis_zero_cycles = 0
                self.pending_axis_started = None
            return False, 'manual override: waiting for zero velocity'
        if source != self.active_source:
            return False, (
                f'{source_name(source)} is not the active source '
                f'({source_name(self.active_source)})')
        if self.pending_source is not None:
            return False, 'source switch in progress'

        axis = self._axis_of(command)
        if self.pending_axis is not None:
            if axis == -1:
                self.command = command
                self.last_command_time = float(now)
                return True, 'zero command accepted during axis switch'
            return False, 'axis switch in progress'
        if (axis != -1 and self.active_axis is not None
                and axis != self.active_axis):
            self.pending_axis = axis
            self.axis_zero_cycles = 0
            self.pending_axis_started = float(now)
            self.command = (0.0, 0.0, 0.0)
            self.last_command_time = None
            return False, (
                f'axis switch to {AXIS_NAMES[axis]} pending zero velocity')

        self.command = command
        self.last_command_time = float(now)
        if axis != -1:
            self.active_axis = axis
        return True, 'accepted'

    def is_single_axis(self, command) -> bool:
        moving = [abs(value) > self.axis_epsilon for value in command]
        return sum(moving) <= 1

    def _axis_of(self, command) -> int:
        for index, value in enumerate(command):
            if abs(value) > self.axis_epsilon:
                return index
        return -1

    # ------------------------------------------------------------------ tick
    def tick(self, now: float, feedback=(0.0, 0.0, 0.0)):
        """Return (command, reason) for this control cycle."""
        if self.safety_latched:
            return (0.0, 0.0, 0.0), f'safety stop: {self.safety_reason}'

        if self.pending_source is not None:
            if (self.switch_started is not None
                    and now - self.switch_started > self.switch_timeout):
                self.latch_safety('source switch timeout')
                return (0.0, 0.0, 0.0), (
                    f'safety stop: {self.safety_reason}')
            if self._feedback_is_zero(feedback):
                self.zero_cycles += 1
            else:
                self.zero_cycles = 0
            if self.zero_cycles >= self.switch_zero_cycles:
                completed = self.pending_source
                self.pending_source = None
                self._activate(completed)
                return (0.0, 0.0, 0.0), (
                    f'switched to {source_name(completed)}')
            return (0.0, 0.0, 0.0), 'waiting for zero velocity to switch'

        if self.pending_axis is not None:
            if (self.pending_axis_started is not None
                    and now - self.pending_axis_started > self.switch_timeout):
                self.latch_safety('axis switch timeout')
                return (0.0, 0.0, 0.0), (
                    f'safety stop: {self.safety_reason}')
            if self._feedback_is_zero(feedback):
                self.axis_zero_cycles += 1
            else:
                self.axis_zero_cycles = 0
            if self.axis_zero_cycles >= self.switch_zero_cycles:
                completed = self.pending_axis
                self.pending_axis = None
                self.pending_axis_started = None
                self.axis_zero_cycles = 0
                self.active_axis = completed
                self.command = (0.0, 0.0, 0.0)
                self.last_command_time = None
                return (0.0, 0.0, 0.0), (
                    f'axis switch to {AXIS_NAMES[completed]} complete')
            return (0.0, 0.0, 0.0), (
                'waiting for zero velocity to switch axis')

        if self.active_source == IDLE:
            return (0.0, 0.0, 0.0), 'idle'

        if self.last_command_time is None:
            return (0.0, 0.0, 0.0), 'no command received yet'
        if now - self.last_command_time > self.command_timeout:
            return (0.0, 0.0, 0.0), (
                f'{source_name(self.active_source)} command timeout')

        if not self.is_single_axis(self.command):
            return (0.0, 0.0, 0.0), 'single-axis invariant violated'
        return self.command, source_name(self.active_source)

    # --------------------------------------------------------------- helpers
    def _activate(self, source):
        self.active_source = source
        self.pending_source = None
        self.pending_axis = None
        self.active_axis = None
        self.command = (0.0, 0.0, 0.0)
        self.last_command_time = None
        self.zero_cycles = 0
        self.axis_zero_cycles = 0
        self.switch_started = None
        self.pending_axis_started = None

    def _feedback_is_zero(self, feedback) -> bool:
        return all(abs(float(value)) <= self.feedback_epsilon
                   for value in feedback)
