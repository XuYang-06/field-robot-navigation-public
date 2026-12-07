"""Validate explicit STM32 bridge scaling without inventing SI calibration.

The supplied bridge interprets raw controller fields through measured gains.
A reported physical top speed alone cannot determine those parameters.
"""
import math


BRIDGE_PARAMETERS = (
    'max_linear_x', 'max_angular_z', 'raw_drive_max', 'raw_turn_max',
    'forward_gain', 'backward_gain', 'left_gain', 'right_gain',
    'raw_drive_limit', 'raw_turn_limit', 'drive_sign', 'turn_sign',
)
VALIDATION_METADATA = ('validated_max_speed', 'validated_max_yaw_rate')
COMMISSIONING_MAPPING = {
    'max_linear_x': .20, 'max_angular_z': .35,
    'raw_drive_max': .10, 'raw_turn_max': .20,
    'forward_gain': 7.8125, 'backward_gain': 6.25,
    'left_gain': 2., 'right_gain': 1.69,
    'drive_sign': -1., 'turn_sign': -1.,
}
COMMISSIONING_STAGES = {
    'initial': {'max_speed': .10, 'max_yaw_rate': .10,
                'raw_drive_limit': .40, 'raw_turn_limit': .12},
    'enhanced': {'max_speed': .20, 'max_yaw_rate': .30,
                 'raw_drive_limit': .80, 'raw_turn_limit': .36},
}


def _finite_number(value, name, positive=True):
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value) or (positive and value <= 0.)):
        raise ValueError('Bridge calibration ' + name + ' must be a finite ' +
                         ('positive number' if positive else 'number'))
    return float(value)


def _read_mapping(calibration, required):
    if not isinstance(calibration, dict):
        raise ValueError('bridge_calibration must be a complete mapping or null')
    missing = [key for key in required if key not in calibration]
    if missing:
        raise ValueError('Missing bridge calibration parameters: ' + ', '.join(missing))
    unknown = sorted(set(calibration) - set(required))
    if unknown:
        raise ValueError('Unknown bridge calibration parameters: ' + ', '.join(unknown))
    values = {key: _finite_number(calibration[key], key, key not in ('drive_sign', 'turn_sign'))
              for key in required}
    for key in ('drive_sign', 'turn_sign'):
        if values[key] not in (-1., 1.):
            raise ValueError('Bridge calibration ' + key + ' must equal -1 or +1')
    for key, ceiling in (('raw_drive_max', .8), ('raw_turn_max', .5),
                         ('raw_drive_limit', .8), ('raw_turn_limit', .5)):
        if values[key] > ceiling:
            raise ValueError('Bridge calibration ' + key + ' exceeds protocol output bound')
    return values


def _check_capacity(profile, values, require_validation):
    speed = _finite_number(profile.get('max_speed'), 'navigation max_speed')
    yaw = _finite_number(profile.get('max_yaw_rate'), 'navigation max_yaw_rate')
    capacities = [(speed, values['max_linear_x'], 'max_linear_x'),
                  (yaw, values['max_angular_z'], 'max_angular_z')]
    if require_validation:
        capacities += [(speed, values['validated_max_speed'], 'validated_max_speed'),
                       (yaw, values['validated_max_yaw_rate'], 'validated_max_yaw_rate')]
    for target, capacity, name in capacities:
        if target > capacity:
            raise ValueError('Bridge calibration ' + name + ' does not cover navigation limits')
    for target, normalizer, base, gain, limit, direction in (
            (speed, values['max_linear_x'], values['raw_drive_max'], values['forward_gain'],
             values['raw_drive_limit'], 'forward'),
            (speed, values['max_linear_x'], values['raw_drive_max'], values['backward_gain'],
             values['raw_drive_limit'], 'backward'),
            (yaw, values['max_angular_z'], values['raw_turn_max'], values['left_gain'],
             values['raw_turn_limit'], 'left'),
            (yaw, values['max_angular_z'], values['raw_turn_max'], values['right_gain'],
             values['raw_turn_limit'], 'right')):
        predicted = target / normalizer * base * gain
        if not math.isfinite(predicted) or predicted > limit + 1e-12:
            raise ValueError('Bridge calibration saturates ' + direction + ' at navigation limit')


def resolve_bridge_parameters(profile, enable_motion=False):
    """Return twelve ROS parameters, preserving calibrated mode requirements.

    Explicit commissioning stages bound the existing bridge's software mapping.
    Neither stage declares a physically measured speed calibration.
    The profile loader owns the separate commissioning-mode startup conditions.
    """
    if not isinstance(enable_motion, bool):
        raise ValueError('enable_motion must be an explicit boolean')
    if profile.get('motion_mode') == 'commissioning':
        stage = profile.get('commissioning_stage', 'initial')
        if not isinstance(stage, str) or stage not in COMMISSIONING_STAGES:
            raise ValueError('commissioning_stage must be initial or enhanced')
        bounds = COMMISSIONING_STAGES[stage]
        if profile.get('bridge_calibration') is not None:
            raise ValueError('Commissioning requires bridge_calibration=null')
        if profile.get('calibration_confirmed') is not False:
            raise ValueError('Commissioning requires calibration_confirmed=false; '
                             'the trial mapping is not a speed calibration')
        values = _read_mapping(profile.get('bridge_test_mapping'), BRIDGE_PARAMETERS)
        speed = _finite_number(profile.get('max_speed'), 'navigation max_speed')
        yaw = _finite_number(profile.get('max_yaw_rate'), 'navigation max_yaw_rate')
        if speed > bounds['max_speed'] or yaw > bounds['max_yaw_rate']:
            raise ValueError('Commissioning ' + stage + ' nominal limits are at most ' +
                             str(bounds['max_speed']) + ' m/s and ' +
                             str(bounds['max_yaw_rate']) + ' rad/s')
        if (values['raw_drive_limit'] > bounds['raw_drive_limit'] or
                values['raw_turn_limit'] > bounds['raw_turn_limit']):
            raise ValueError('Commissioning ' + stage + ' raw limits are at most ' +
                             str(bounds['raw_drive_limit']) + ' drive and ' +
                             str(bounds['raw_turn_limit']) + ' turn')
        for key, expected in COMMISSIONING_MAPPING.items():
            if not math.isclose(values[key], expected, rel_tol=0., abs_tol=1e-12):
                raise ValueError('Commissioning must preserve the existing bridge mapping: ' + key)
        _check_capacity(profile, values, require_validation=False)
        return {key: values[key] for key in BRIDGE_PARAMETERS}
    calibration = profile.get('bridge_calibration')
    if calibration is None:
        if enable_motion:
            raise ValueError('Wheel motion requires explicit bridge_calibration; '
                             'reported base speed does not calibrate the STM32 mapping')
        return {}
    values = _read_mapping(calibration, BRIDGE_PARAMETERS + VALIDATION_METADATA)
    _check_capacity(profile, values, require_validation=True)
    return {key: values[key] for key in BRIDGE_PARAMETERS}
