from copy import deepcopy
from jaeger_c5_control.kinematics import JaegerKinematics


# Tool dimensions are measured from the flange at the end of l4 (mm and deg)
DEFAULT_TOOL_PROFILES = {
    'calibration': {
        'type': 'passive',
        'l_tool': 70.0,
        'h_tool': 0.0,
        'w_tool': 0.0,
        'phi_offset_deg': 0.0,
        'open_val': 0.0,
        'close_val': 0.0,
    },
    'vacuum': {
        'type': 'vacuum',
        'l_tool': 38.0,
        'h_tool': 72.0,
        'w_tool': 0.0,
        'phi_offset_deg': 0.0,
        'open_val': 0.0,
        'close_val': 100.0,
    },
    'servo': {
        'type': 'servo',
        'l_tool': 70.0,
        'h_tool': 0.0,
        'w_tool': 0.0,
        'phi_offset_deg': 0.0,
        'open_val': 0.0,
        'close_val': 90.0,
    },
    'jgy370': {
        'type': 'jgy370',
        'l_tool': 70.0,
        'h_tool': 0.0,
        'w_tool': 0.0,
        'phi_offset_deg': 0.0,
        'open_val': 0.0,
        'close_val': 500.0,
    },
}


class Gripper:
    """Unified end-effector controller (calibration pointer, vacuum pump, 6V servo, or JGY370)."""

    def __init__(
        self,
        send_cmd_fn,
        kinematics: JaegerKinematics,
        mode: str = 'calibration',
        l_tool_calibration: float = 70.0,
        w_tool: float = 0.0,
    ):
        self._send = send_cmd_fn
        self._kin = kinematics
        self.profiles = deepcopy(DEFAULT_TOOL_PROFILES)
        self.profiles['calibration']['l_tool'] = float(l_tool_calibration)
        self.profiles['calibration']['w_tool'] = float(w_tool)

        self.mode = 'calibration'
        self.is_closed = False
        self.last_command = 0.0
        self.set_mode(mode, silent=True)

    def set_mode(self, mode: str, silent: bool = False) -> bool:
        key = mode.lower().strip()
        if key not in self.profiles:
            print(f"[ERROR] Unknown tool '{mode}'. Available: {list(self.profiles.keys())}")
            return False

        cfg = self.profiles[key]
        self.mode = key
        self._kin.set_tool(
            l_tool=cfg['l_tool'],
            w_tool=cfg['w_tool'],
            h_tool=cfg['h_tool'],
            phi_offset_deg=cfg['phi_offset_deg'],
        )
        if cfg['type'] == 'passive':
            self.stop(silent=True)

        if not silent:
            print(
                f"[TOOL] Active: {key.upper()} "
                f"(l_tool={cfg['l_tool']} mm, h={cfg['h_tool']} mm, w={cfg['w_tool']} mm | "
                f"l4+l_tool={self._kin.l4 + cfg['l_tool']:.1f} mm)"
            )
        return True

    def open(self):
        """Open gripper or release vacuum."""
        cfg = self.profiles[self.mode]
        if cfg['type'] == 'passive':
            print("[WARN] Active tool ('calibration') is passive.")
            return
        self.set_position(cfg['open_val'])
        self.is_closed = False

    def close(self):
        """Close gripper or engage vacuum at 100%."""
        cfg = self.profiles[self.mode]
        if cfg['type'] == 'passive':
            print("[WARN] Active tool ('calibration') is passive.")
            return
        self.set_position(cfg['close_val'])
        self.is_closed = True

    def set_position(self, value: float):
        """Send tool setpoint: % (vacuum), deg (servo 0..180), or encoder ticks (jgy370)."""
        cfg = self.profiles[self.mode]
        t = cfg['type']
        if t == 'passive':
            print("[WARN] Active tool ('calibration') does not accept PWM commands.")
            return

        val = float(value)
        if t == 'vacuum':
            val = max(0.0, min(100.0, val))
        elif t == 'servo':
            val = max(0.0, min(180.0, val))

        self.last_command = val
        self._send(f'TOOL:{val:.1f}')
        print(f"[GRIPPER] Mode={self.mode.upper()} -> TOOL:{val:.1f}")

    def set_vacuum(self, percent: float):
        """Explicit helper for vacuum pump duty (0..100%)."""
        if self.profiles[self.mode]['type'] != 'vacuum':
            print(f"[WARN] Vacuum locked: active tool is '{self.mode}'. Run set_mode('vacuum') first.")
            return
        self.set_position(percent)

    def set_speed(self, duty_percent: float):
        """Open-loop duty cycle (-85..+85%) for JGY370 motor."""
        if self.profiles[self.mode]['type'] != 'jgy370':
            print("[WARN] TOOL_SPD is only valid in 'jgy370' mode.")
            return
        duty = max(-85.0, min(85.0, float(duty_percent)))
        self._send(f'TOOL_SPD:{duty:.1f}')
        print(f"[GRIPPER] JGY370 open-loop speed: {duty:+.1f}%")

    def zero(self):
        """Reset JGY370 quadrature encoder tick counter to 0."""
        self._send('TOOL_ZERO')
        print("[GRIPPER] Encoder counter reset to 0 ticks.")

    def stop(self, silent: bool = False):
        """Stop end-effector output immediately."""
        t = self.profiles[self.mode]['type']
        self._send('TOOL_SPD:0.0' if t == 'jgy370' else 'TOOL:0.0')
        self.last_command = 0.0
        self.is_closed = False
        if not silent:
            print("[STOP] End-effector stopped.")
