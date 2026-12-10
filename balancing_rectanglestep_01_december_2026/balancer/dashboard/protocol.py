"""Bounded wire commands and portable calibration-file validation."""
import hashlib
import json
import math

COMPAT = 27020001
FIELDS = ('kp', 'ki', 'kd', 'speed', 'accel', 'fall', 'window', 'tau', 'derivative_tau')
LIMITS = ((0,200),(0,50),(0,20),(.02,1),(.1,10),(10,35),(1,8),(.05,2),(.005,.2))
UNITS = ('m/s²/rad','m/s²/(rad·s)','m/s²/(rad/s)','m/s','m/s²','deg','deg','s','s')

def finite_number(v):
    return type(v) in (float, int) and math.isfinite(v)

def settings_command(values):
    if len(values) != 9 or any(not finite_number(x) or not lo <= x <= hi
                             for x, (lo, hi) in zip(values, LIMITS)):
        raise ValueError('Invalid settings/range')
    if values[6] >= values[5]:
        raise ValueError('Arm window must be smaller than fall angle')
    return 'set ' + ' '.join(format(x, '.8g') for x in values)

def validate_calibration(record):
    if record.get('version') != 1 or record.get('compat') != COMPAT:
        raise ValueError('Incompatible calibration version/configuration')
    if record.get('axes') != 'forward,left,up' or record.get('units') != 'gyro:deg/s;gravity:m/s2':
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
            telemetry.get('calibrated') is True and telemetry.get('healthy') is True and
            telemetry.get('armed') is False and not telemetry.get('pending'))
