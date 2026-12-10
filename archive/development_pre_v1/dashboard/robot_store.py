"""Persistent bench configuration and trial records. No motor controller."""
from pathlib import Path
import copy, hashlib, json, math, os, tempfile, uuid
from datetime import datetime, timezone

ROOT=Path(__file__).resolve().parents[1]
DATA=Path(os.environ.get('NEGENTROPY_DATA_DIR',str(ROOT/'data')))
NAMES=('left_hip','left_knee','right_hip','right_knee')

def defaults():
    return {'version':1,'geometry':{'height_mm':152.4,'thigh_length_mm':2.611*25.4,
        'shin_length_mm':None,'knee_axis_height_mm':1.629*25.4,'foot_radius_mm':6.0},
        'geometry_notes':'Knee height is not shin length. Foot radius is an assumed default; confirm from CAD.',
        'servos':{name:{'zero_us':1500,'min_us':1100,'max_us':1900,'direction':1,
                        'us_per_degree':None,'calibrated':False} for name in NAMES},
        'pid':{axis:{'kp':0.,'ki':0.,'kd':0.,'setpoint_deg':0.,'output_limit_us':100.} for axis in ('pitch','roll')},
        'gait':{'step_mm':5.,'lift_mm':4.,'period_s':4.},
        'hardware':{'esp32_board':'UNCONFIRMED','imu_orientation':'UNCONFIRMED','pins_confirmed':False},
        'notes':'Bench setup only. No walking controller implemented.'}

def revision(config):
    return hashlib.sha256(json.dumps(config,sort_keys=True,allow_nan=False).encode()).hexdigest()[:12]

def validate(c):
    if c.get('version')!=1: raise ValueError('Unsupported robot settings version.')
    def number(v,lo,hi):
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not lo<=v<=hi:
            raise ValueError(f'Expected a finite number in {lo}..{hi}.')
    for k,v in c['geometry'].items():
        if k=='shin_length_mm' and v is None: continue
        number(v,.1,1000)
    for name in NAMES:
        s=c['servos'][name]
        for k in ('min_us','zero_us','max_us'): number(s[k],1000,2000)
        if not s['min_us']<=s['zero_us']<=s['max_us']: raise ValueError('Servo zero must be within its pulse limits.')
        if s['direction'] not in (-1,1): raise ValueError('Servo direction must be -1 or +1.')
        if s['us_per_degree'] is not None: number(s['us_per_degree'],.1,100)
        if not isinstance(s['calibrated'],bool): raise ValueError('Calibration flag must be boolean.')
        if s['calibrated'] and s['us_per_degree'] is None: raise ValueError('Measure pulse-per-degree before marking a servo calibrated.')
    for p in c['pid'].values():
        for k in ('kp','ki','kd'): number(p[k],0,10000)
        number(p['setpoint_deg'],-45,45);number(p['output_limit_us'],0,300)
    for k,lo,hi in (('step_mm',0,100),('lift_mm',0,100),('period_s',1,30)):
        number(c['gait'][k],lo,hi)
    json.dumps(c,allow_nan=False)
    return c

def atomic(path,text):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(dir=path.parent,suffix='.tmp')
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f: f.write(text)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp): os.unlink(tmp)

def load(data=DATA):
    path=Path(data)/'robot_settings.json'
    return validate(json.loads(path.read_text())) if path.exists() else defaults()

def save(c,note='',expected=None,data=DATA):
    c=copy.deepcopy(validate(c));data=Path(data)
    if expected is not None and revision(load(data))!=expected:
        raise ValueError('Settings changed in another window. Reload before saving.')
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    record={'time_utc':stamp,'revision':revision(c),'note':note,'settings':c}
    atomic(data/'settings_history'/f'{stamp}_{uuid.uuid4().hex[:6]}.json',json.dumps(record,indent=2))
    atomic(data/'robot_settings.json',json.dumps(c,indent=2))
    return record

def record_run(csv_text,c,summary,data=DATA):
    validate(c);folder=Path(data)/'runs';key=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'_'+uuid.uuid4().hex[:8]
    atomic(folder/(key+'.csv'),csv_text)
    atomic(folder/(key+'.json'),json.dumps({'settings':c,'revision':revision(c),'summary':summary},indent=2))
    return key

def header(c):
    validate(c);g=c['geometry']
    lines=['#pragma once','#include <math.h>','// Bench reference only; no walking controller.','constexpr bool WALKING_ENABLED = false;']
    for k,v in g.items(): lines.append(f'constexpr float {k.upper()} = '+('NAN' if v is None else f'{v:.7f}f')+';')
    for name,s in c['servos'].items():
        for k in ('zero_us','min_us','max_us','direction'):
            lines.append(f'constexpr int {name.upper()}_{k.upper()} = {int(s[k])};')
        scale='NAN' if s['us_per_degree'] is None else f'{s["us_per_degree"]:.7f}f'
        lines.append(f'constexpr float {name.upper()}_US_PER_DEGREE = {scale};')
    for k,v in c['gait'].items(): lines.append(f'constexpr float GAIT_{k.upper()} = {float(v):.7f}f;')
    for axis,p in c['pid'].items():
        for k,v in p.items(): lines.append(f'constexpr float {axis.upper()}_{k.upper()} = {float(v):.7f}f;')
    return '\n'.join(lines)+'\n'
