"""Mapping between servo angles, finger closures and URDF joint angles.

Every finger has two servos (tendons), servo order = firmware order::

    servo 2*f      base servo        bends the base joint (MCP) only
    servo 2*f + 1  all-joints servo  its tendon runs over all joints of the finger

and two degrees of freedom, both 0 = stretched, 1 = fully bent::

    base closure   b    base joint (MCP)
    distal closure d    middle + tip joint (PIP + DIP, thumb: IP)

Servo angles (o = open angle, c = closed angle, k = flex_per_base)::

    base servo       = o_b + b * (c_b - o_b)
    all-joints servo = o_a + sign_a * (k * b * |c_b - o_b| + d * (|c_a - o_a| - k * |c_b - o_b|))

i.e. when the base bends, the all-joints servo turns by the same number of
degrees (k = 1) so that its tendon follows the base joint; the rest of its
range bends the distal joints. b = d = 1 (fist) puts both servos at "closed".

Joint angles::

    q_base   = b * base_joint_closed     (*_mcp_joint)
    q_distal = d * distal_joint_closed   (*_pip_joint, thumb_ip_joint)

The remaining joints (DIP) follow from the <mimic> tags of the URDF:
    q = multiplier * q_mimicked + offset
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple


def _clamp(value: float, lo: float, hi: float) -> float:
    return min(max(value, lo), hi)


class FingerActuation:
    """Base + all-joints servo of one finger."""

    def __init__(self, base_open: float, base_closed: float, flex_open: float,
                 flex_closed: float, flex_per_base: float = 1.0):
        self.base_open, self.base_closed = float(base_open), float(base_closed)
        self.flex_open, self.flex_closed = float(flex_open), float(flex_closed)
        self.k = float(flex_per_base)
        self.base_span = abs(self.base_closed - self.base_open)
        self.flex_span = abs(self.flex_closed - self.flex_open)
        self.base_dir = 1.0 if self.base_closed >= self.base_open else -1.0
        self.flex_dir = 1.0 if self.flex_closed >= self.flex_open else -1.0
        # all-joints travel that bends the distal joints (with the base straight)
        self.distal_span = self.flex_span - self.k * self.base_span
        if self.base_span == 0.0 or self.flex_span == 0.0:
            raise ValueError('open and closed servo angle must differ')
        if self.k < 0.0 or self.distal_span <= 0.0:
            raise ValueError('flex_per_base * base range must be smaller than the '
                             'all-joints servo range')

    def to_servos(self, base: float, distal: float) -> Tuple[float, float]:
        b, d = _clamp(base, 0.0, 1.0), _clamp(distal, 0.0, 1.0)
        s_base = self.base_open + self.base_dir * b * self.base_span
        s_flex = self.flex_open + self.flex_dir * (self.k * b * self.base_span
                                                   + d * self.distal_span)
        return s_base, s_flex

    def to_closures(self, s_base: float, s_flex: float) -> Tuple[float, float]:
        b = _clamp((s_base - self.base_open) * self.base_dir / self.base_span, 0.0, 1.0)
        flex_travel = (s_flex - self.flex_open) * self.flex_dir
        d = _clamp((flex_travel - self.k * b * self.base_span) / self.distal_span, 0.0, 1.0)
        return b + 0.0, d + 0.0  # + 0.0 turns -0.0 into 0.0


class ActuatorMap:
    """Servo <-> closure <-> joint angle mapping of all fingers.

    All per-servo lists have 2 * n_fingers entries in firmware order
    (base, all-joints, base, all-joints, ...), all per-finger lists n_fingers.
    """

    def __init__(self, fingers: Sequence[str], servo_open_deg: Sequence[float],
                 servo_closed_deg: Sequence[float], flex_per_base: Sequence[float],
                 base_joints: Sequence[str], distal_joints: Sequence[str],
                 base_joint_closed_rad: Sequence[float],
                 distal_joint_closed_rad: Sequence[float]):
        n = len(fingers)
        if not (len(servo_open_deg) == len(servo_closed_deg) == 2 * n):
            raise ValueError(f'servo_open_deg / servo_closed_deg need {2 * n} values '
                             '(base and all-joints servo per finger)')
        for name, lst in (('flex_per_base', flex_per_base), ('base_joints', base_joints),
                          ('distal_joints', distal_joints),
                          ('base_joint_closed_rad', base_joint_closed_rad),
                          ('distal_joint_closed_rad', distal_joint_closed_rad)):
            if len(lst) != n:
                raise ValueError(f'{name} needs {n} values (one per finger)')
        for q in list(base_joint_closed_rad) + list(distal_joint_closed_rad):
            if q == 0.0:
                raise ValueError('joint angles at "closed" must not be 0')
        self.fingers = list(fingers)
        self.servo_open = [float(v) for v in servo_open_deg]
        self.servo_closed = [float(v) for v in servo_closed_deg]
        self.actuation = []
        for f, name in enumerate(self.fingers):
            try:
                self.actuation.append(FingerActuation(
                    servo_open_deg[2 * f], servo_closed_deg[2 * f],
                    servo_open_deg[2 * f + 1], servo_closed_deg[2 * f + 1], flex_per_base[f]))
            except ValueError as exc:
                raise ValueError(f'{name}: {exc}') from exc
        self.base_joints = list(base_joints)
        self.distal_joints = list(distal_joints)
        self.base_joint_closed = [float(v) for v in base_joint_closed_rad]
        self.distal_joint_closed = [float(v) for v in distal_joint_closed_rad]

    @property
    def n_fingers(self) -> int:
        return len(self.fingers)

    @property
    def n_servos(self) -> int:
        return 2 * len(self.fingers)

    @property
    def servo_names(self) -> List[str]:
        return [f'{f}_{kind}' for f in self.fingers for kind in ('base', 'all')]

    def open_servos(self) -> List[float]:
        return list(self.servo_open)

    def to_servos(self, base: Sequence[float], distal: Sequence[float]) -> List[float]:
        out: List[float] = []
        for act, b, d in zip(self.actuation, base, distal):
            out.extend(act.to_servos(b, d))
        return out

    def to_closures(self, servos: Sequence[float]) -> Tuple[List[float], List[float]]:
        base, distal = [], []
        for f, act in enumerate(self.actuation):
            b, d = act.to_closures(servos[2 * f], servos[2 * f + 1])
            base.append(b)
            distal.append(d)
        return base, distal

    def joint_index(self, joint_name: str) -> Optional[Tuple[int, str]]:
        """(finger index, 'base' | 'distal') of an actuated joint, else None."""
        if joint_name in self.base_joints:
            return self.base_joints.index(joint_name), 'base'
        if joint_name in self.distal_joints:
            return self.distal_joints.index(joint_name), 'distal'
        return None

    def joint_to_closure(self, finger: int, kind: str, q: float) -> float:
        closed = self.base_joint_closed if kind == 'base' else self.distal_joint_closed
        return _clamp(q / closed[finger], 0.0, 1.0)

    def joint_values(self, base: Sequence[float], distal: Sequence[float]) -> Dict[str, float]:
        values = {}
        for f in range(self.n_fingers):
            values[self.base_joints[f]] = _clamp(base[f], 0.0, 1.0) * self.base_joint_closed[f]
            values[self.distal_joints[f]] = (_clamp(distal[f], 0.0, 1.0)
                                             * self.distal_joint_closed[f])
        return values


@dataclass
class JointInfo:
    name: str
    lower: float = -math.inf
    upper: float = math.inf
    mimic_of: Optional[str] = None
    multiplier: float = 1.0
    offset: float = 0.0


class JointModel:
    """Movable joints of the URDF and their mimic relations."""

    def __init__(self, joints: Optional[List[JointInfo]] = None):
        self.joints: Dict[str, JointInfo] = {j.name: j for j in (joints or [])}
        self.order: List[str] = [j.name for j in (joints or [])]

    @classmethod
    def from_urdf(cls, urdf_xml: str) -> 'JointModel':
        root = ET.fromstring(urdf_xml)
        joints = []
        for el in root.findall('joint'):
            if el.get('type') in ('fixed', 'floating', 'planar', None):
                continue
            info = JointInfo(el.get('name'))
            limit = el.find('limit')
            if limit is not None and el.get('type') != 'continuous':
                info.lower = float(limit.get('lower', '-inf'))
                info.upper = float(limit.get('upper', 'inf'))
            mimic = el.find('mimic')
            if mimic is not None:
                info.mimic_of = mimic.get('joint')
                info.multiplier = float(mimic.get('multiplier', '1.0'))
                info.offset = float(mimic.get('offset', '0.0'))
            joints.append(info)
        return cls(joints)

    def __contains__(self, name: str) -> bool:
        return name in self.joints

    def is_mimic(self, name: str) -> bool:
        return name in self.joints and self.joints[name].mimic_of is not None

    def clamp(self, name: str, value: float) -> float:
        info = self.joints.get(name)
        if info is None:
            return value
        return _clamp(value, info.lower, info.upper)

    def expand(self, values: Dict[str, float]) -> Tuple[List[str], List[float]]:
        """Return all joint names/positions; mimic joints are computed.

        Independent joints missing in ``values`` are reported as 0.0. If the
        model is empty (no URDF yet) only the given values are returned.
        """
        if not self.joints:
            return list(values.keys()), list(values.values())
        resolved: Dict[str, float] = {}

        def resolve(name: str, depth: int = 0) -> float:
            if name in resolved:
                return resolved[name]
            info = self.joints.get(name)
            if info is None or info.mimic_of is None or depth > 10:
                value = values.get(name, 0.0)
            else:
                value = info.multiplier * resolve(info.mimic_of, depth + 1) + info.offset
            resolved[name] = value
            return value

        names = list(self.order)
        return names, [resolve(n) for n in names]
