"""Opt-in motor profile (spawn_masqiller.launch.py motor_profile:=oneleg, or MASQ_MOTOR_PROFILE=oneleg), the
partner's one-leg plan, 31 Dec 2026. Default '' changes nothing (steering
is 5:1 by default, with or without the profile; steer_gear:=3 gives the old 3:1). Sets: steering NEMA17 5:1 1.4 A with AS5600
(stepper_model_oneleg.yaml), lift 25GA-370 DC gearmotor + encoder (lift_dc.py instead of lift_actuator.py), width
NEMA17 3:1 (about 45 N per arm, width_effort 45), drive GM37-555 (motor_model)."""
import os
import re
import xml.etree.ElementTree as ET

STEER_EFFORT_NM = 1.72      # 5:1 x 0.90 x 0.41 N m x 1.4/1.5 (3:1 keeps the URDF placeholder 1.2)
# steering reduction (launch arg steer_gear, env MASQ_STEER_GEAR): '5' = 5:1 at 1.4 A | '3' = old 3:1 at 1.2 A
# 31 Dec 2026: default changed 3 -> 5 (user approved). 3:1 is SUPERSEDED, not removed (steer_gear:=3): in the stepper
# model 3:1 at 1.2 A lost steps in the steering test (flat and 20 deg), 5:1 at 1.4 A lost none (change_reasons).
DEFAULT_STEER_GEAR = '5'
WIDTH_EFFORT_N = '45'       # 3:1 estimate (change_reasons/53), not measured


def name(context):
    p = context.launch_configurations.get('motor_profile', '')
    if p not in ('', 'oneleg'):
        raise RuntimeError(f"motor_profile: '' or oneleg, not {p!r}")
    return p


def lift(context):
    """Lift motor: 'dc' (25GA-370 + encoder, lift_dc.py, 8 mm/s) | 'stepper' (NEMA17, 12 mm/s).
    1 Jan 2027: default changed stepper -> dc (user asked for the motors to be replaced, change 62). The stepper lift is
    SUPERSEDED, not removed: lift_motor:=stepper or MASQ_LIFT_MOTOR=stepper. Unset + an explicit stepper_axes with
    'lift' (stepper model of the lifts) also means stepper."""
    c = context.launch_configurations
    m = c.get('lift_motor', '')
    if m not in ('', 'dc', 'stepper'):
        raise RuntimeError(f"lift_motor: dc or stepper, not {m!r}")
    wants_model = c.get('stepper_model') == 'true' and 'lift' in c.get('stepper_axes', '')
    if name(context):
        if m == 'stepper':
            raise RuntimeError('motor_profile:=oneleg has DC lifts: drop lift_motor:=stepper')
        return 'dc'
    if m == 'dc' and wants_model:
        raise RuntimeError('lift_motor:=dc and stepper_axes with lift contradict each other')
    return m or ('stepper' if wants_model else 'dc')


def gear(context):
    if name(context):
        return '5'
    g = context.launch_configurations.get('steer_gear', '') or DEFAULT_STEER_GEAR
    if g not in ('3', '5'):
        raise RuntimeError(f'steer_gear: 3 or 5, not {g!r}')
    return g


def apply(context):
    """Override the launch arguments the profile stands for (call first in the OpaqueFunction)."""
    c = context.launch_configurations
    if not name(context):
        m = lift(context)                       # before stepper_axes is filled in below
        c['lift_motor'] = m
        c['stepper_axes'] = c.get('stepper_axes') or ('steer' if m == 'dc' else 'steer,lift')
        return
    c['lift_motor'] = lift(context)
    c.update(stepper_model='true', stepper_axes='steer', steer_encoders='true', motor_model='true')
    c['width_effort'] = c.get('width_effort') or WIDTH_EFFORT_N
    c['motor_variant'] = c.get('motor_variant') or 'gm37_555pm_12v_250rpm_enc'


def stepper_config(context, cfg_dir):
    return os.path.join(cfg_dir, 'stepper_model_oneleg.yaml' if gear(context) == '5' else 'stepper_model.yaml')


def urdf(context, text):
    """Raise the steering joint torque limit from the 3:1 placeholder 1.2 N m to the 5:1 / 1.4 A holding torque."""
    if gear(context) != '5':
        return text
    root = ET.fromstring(text)
    n = 0
    for j in root.findall('joint'):
        if re.fullmatch(r'(front|rear)_(left|right)_steer_joint', j.get('name', '')):
            j.find('limit').set('effort', str(STEER_EFFORT_NM))
            n += 1
    if n != 4:
        raise RuntimeError(f'motor_profile: expected 4 steer joints, found {n}')
    return ET.tostring(root, encoding='unicode')
