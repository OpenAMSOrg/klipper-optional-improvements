# Limit the jerk of Z moves (the "max_z_jerk" option of the printer section)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import chelper

MAX_SMOOTH_TIME = 0.100

class ZJerk:
    def __init__(self, config):
        self.printer = config.get_printer()
        pconfig = config.getsection('printer')
        self.max_z_jerk = pconfig.getfloat('max_z_jerk', 0., minval=0.)
        self.smooth_time = 0.
        self.stepper_kinematics = []
        if not self.max_z_jerk:
            # Leave the step generation as it is
            return
        self.toolhead = self.printer.lookup_object('toolhead')
        self.motion_queuing = self.printer.lookup_object('motion_queuing')
        max_accel = pconfig.getfloat('max_accel', above=0.)
        self.max_z_accel = pconfig.getfloat('max_z_accel', max_accel, above=0.)
        self.corner_velocity = pconfig.getfloat('square_corner_velocity', 5.,
                                                minval=0.)
        smooth_time = self._calc_smooth_time(self.max_z_jerk, config.error)
        # An input shaper wraps these stepper kinematics later (on connect)
        self._setup_steppers(config)
        self._set_smooth_time(smooth_time)
        # Homing and probing moves are not smoothed
        self.printer.register_event_handler("homing:homing_move_begin",
                                            self._handle_homing_move_begin)
        self.printer.register_event_handler("homing:homing_move_end",
                                            self._handle_homing_move_end)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command("SET_Z_JERK_LIMIT", self.cmd_SET_Z_JERK_LIMIT,
                               desc=self.cmd_SET_Z_JERK_LIMIT_help)
    def _setup_steppers(self, config):
        ffi_main, ffi_lib = chelper.get_ffi()
        for s in self.toolhead.get_kinematics().get_steppers():
            if not s.is_active_axis('z'):
                continue
            orig_sk = s.get_stepper_kinematics()
            sk = ffi_main.gc(ffi_lib.z_jerk_alloc(), ffi_lib.free)
            if ffi_lib.z_jerk_set_sk(sk, orig_sk):
                raise config.error("Option 'max_z_jerk' needs Z steppers that"
                                   " move only the Z axis (not %s)"
                                   % (s.get_name(),))
            s.set_stepper_kinematics(sk)
            self.stepper_kinematics.append((sk, orig_sk))
        if not self.stepper_kinematics:
            raise config.error("Option 'max_z_jerk' needs a Z stepper")
    def _calc_smooth_time(self, max_z_jerk, error):
        # The largest changes in an instant are either from full acceleration
        # to full deceleration (a move that never cruises), or the start of
        # an acceleration together with the cornering velocity
        if not max_z_jerk:
            return 0.
        accel = self.max_z_accel
        half_time = max(2. * accel, .5 * (accel + math.sqrt(
            accel**2 + 4. * max_z_jerk * self.corner_velocity))) / max_z_jerk
        smooth_time = 2. * half_time
        if smooth_time > MAX_SMOOTH_TIME:
            raise error("max_z_jerk of %.0f is too low: Z moves would be"
                        " smoothed over %.0fms (at most %.0fms)"
                        % (max_z_jerk, smooth_time * 1000.,
                           MAX_SMOOTH_TIME * 1000.))
        return smooth_time
    def _set_smooth_time(self, smooth_time):
        self.toolhead.flush_step_generation()
        ffi_main, ffi_lib = chelper.get_ffi()
        for sk, orig_sk in self.stepper_kinematics:
            ffi_lib.z_jerk_set_half_time(sk, .5 * smooth_time)
        self.smooth_time = smooth_time
        self.printer.send_event("z_jerk:update_kinematics")
        self.motion_queuing.check_step_generation_scan_windows()
    def _set_bypass(self, bypass):
        self.toolhead.flush_step_generation()
        ffi_main, ffi_lib = chelper.get_ffi()
        for sk, orig_sk in self.stepper_kinematics:
            ffi_lib.z_jerk_set_bypass(sk, bypass)
    def set_max_z_jerk(self, max_z_jerk, error):
        smooth_time = self._calc_smooth_time(max_z_jerk, error)
        self._set_smooth_time(smooth_time)
        self.max_z_jerk = max_z_jerk
    def _handle_homing_move_begin(self, hmove):
        self._set_bypass(1)
    def _handle_homing_move_end(self, hmove):
        self._set_bypass(0)
    def get_status(self, eventtime):
        return {'max_z_jerk': self.max_z_jerk,
                'smooth_time': self.smooth_time}
    cmd_SET_Z_JERK_LIMIT_help = "Set the jerk limit of Z moves"
    def cmd_SET_Z_JERK_LIMIT(self, gcmd):
        max_z_jerk = gcmd.get_float('MAX_Z_JERK', None, minval=0.)
        if max_z_jerk is not None:
            self.set_max_z_jerk(max_z_jerk, gcmd.error)
        gcmd.respond_info("max_z_jerk: %.0f smooth_time: %.6f"
                          % (self.max_z_jerk, self.smooth_time))

def load_config(config):
    return ZJerk(config)
