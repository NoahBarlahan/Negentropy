"""Bounded wire commands and portable calibration-file validation."""
import hashlib
import json
import math

COMPAT = 27020002
FIRMWARE = 'phase2-5'
BUILD = 'phase2-keys-pd-1'

def control_summary(t):
    return (f"Pitch target: {t.get('target_deg','?')} deg ({t.get('target_source','calibration')}) | gyro bias calibrated: {t.get('gyro_bias_calibrated',t.get('calibrated','?'))}\n"
            + 'BALANCE ONLY | angle I: DISABLED | idle position hold: DISABLED | acceleration = P + D + travel contribution\n'
            + ' | '.join(f'{label}={t.get(key, "?")}' for label,key in (
                ('error (deg)','error_deg'),('P','p_accel'),('D','d_accel'),
                ('requested accel','requested_accel'),('applied accel','command_accel'),('travel accel','motion_accel'))))
FIELDS = ('kp', 'kd', 'speed', 'accel', 'fall', 'window', 'tau', 'derivative_tau')
LIMITS = ((0,200),(0,20),(.02,1),(.1,10),(10,50),(1,8),(.05,2),(.005,.2))
UNITS = ('m/s^2/rad','m/s^2/(rad/s)','m/s','m/s^2','deg','deg','s','s')

def finite_number(v):
    return type(v) in (float, int) and math.isfinite(v)

def settings_command(values, save=False):
    if len(values) != 8 or any(not finite_number(x) or not lo <= x <= hi
                             for x, (lo, hi) in zip(values, LIMITS)):
        raise ValueError('Invalid settings/range')
    if values[5] >= values[4]:
        raise ValueError('Arm window must be smaller than fall angle')
    return ('set_save ' if save else 'set ') + ' '.join(format(x, '.8g') for x in values)

def validate_calibration(record):
    if record.get('version') != 1 or record.get('compat') != COMPAT:
        raise ValueError('Incompatible calibration version/configuration')
    if record.get('axes') != 'right,forward,up' or record.get('units') != 'gyro:deg/s;gravity:m/s2':
        raise ValueError('Wrong calibration axes or units')
    bias, gravity = record.get('bias', []), record.get('gravity', [])
    if (not isinstance(bias,list) or not isinstance(gravity,list) or
        len(bias) != 3 or len(gravity) != 3 or
        any(not finite_number(x) for x in bias + gravity)):
        raise ValueError('Invalid calibration vectors')
    n = math.sqrt(sum(x*x for x in gravity))
    if any(abs(x) >= 10 for x in bias) or not 9 < n < 10.6 or gravity[2]/n <= .85:
        raise ValueError('Calibration outside supported stationary/upright range')
    return {k:record[k] for k in ('version','compat','axes','units','bias','gravity')}

def digest(record):
    return hashlib.sha256(json.dumps(record,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

def calibration_file(record):
    record = validate_calibration(record)
    return {'calibration':record,'sha256':digest(record)}

def restore_command(document):
    record = validate_calibration(document['calibration'])
    if document.get('sha256') != digest(record):
        raise ValueError('Calibration checksum mismatch')
    numbers = [record['version'],record['compat'],*record['bias'],*record['gravity']]
    return 'restore ' + ' '.join(str(x) for x in numbers)

def encode(command):
    if not command or '\n' in command or '\r' in command or len(command) > 254:
        raise ValueError('Invalid command frame')
    return (command+'\n').encode('ascii')

def may_arm(telemetry, age):
    return (age < .3 and telemetry.get('mode') == 'balance' and
            (telemetry.get('calibrated') is True or telemetry.get('manual_target') is True) and
            telemetry.get('healthy') is True and
            telemetry.get('armed') is False and not telemetry.get('testing') and
            telemetry.get('servo_pwm_ready') is True and
            telemetry.get('firmware') == 'phase2-5' and not telemetry.get('pending'))


def wheel_test_command(wheel, hz):
    if type(wheel) is not int or wheel not in (0,1) or type(hz) is not int or not 0 < abs(hz) <= 200:
        raise ValueError('Wheel 0/1, signed nonzero speed up to 200 microsteps/s')
    return f'test {wheel} {hz}'

def directions_command(left, right):
    if type(left) is not bool or type(right) is not bool:
        raise ValueError('Direction inversions must be boolean')
    return f'directions {int(left)} {int(right)}'


def height_command(left_us):
    if type(left_us) is not int or not 1250 <= left_us <= 1750:
        raise ValueError('Height pulse must be an integer from 1250 to 1750 us')
    return f'height {left_us}'


def move_command(cm):
    if not finite_number(cm) or not 1 <= abs(cm) <= 50:
        raise ValueError('Distance magnitude must be 1-50 cm')
    return f'move {cm:.6g}'


def servo_speed_command(speed):
    if type(speed) is not int or not 10 <= speed <= 500:
        raise ValueError('Servo speed must be an integer from 10 to 500 us/s')
    return f'height_speed {speed}'
