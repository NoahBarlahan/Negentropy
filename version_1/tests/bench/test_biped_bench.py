import math
import sys
from pathlib import Path
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'/'biped_bench'))
from core import Orientation, angles, config_commands, defaults, parse, stationary_bias

def test_packets_and_untrusted_numbers():
    assert parse('IMU1,4294967295,0,0,1,0,0,0')[0]=='imu'
    for line in ('IMU1,0,0,0,nan,0,0,0','IMU1,-1,0,0,1,0,0,0',
                 'IMU1,0,0,0,1,0,0,inf','INFO initialized',
                 'CTRL1,0,STEP,nan,15,1500,1500,1500,1500,1500,1500,1500,1500'):
        assert parse(line) is None
    row=parse('CTRL1,100,STEP,.25,15,1510,1520,1490,1480,1500,1500,1500,1500')
    assert row[2]=='STEP' and row[5][:4]==(1510,1520,1490,1480)

def test_unmeasured_defaults_cannot_imply_motion():
    rows=defaults();assert all(r['amplitude']==0 and not r['measured'] for r in rows)
    assert len(config_commands(rows))==4
    rows[2]['amplitude']=101
    with pytest.raises(ValueError):config_commands(rows)

def test_quaternion_timing_wrap_and_relative_yaw():
    f=Orientation();stamp=2**32-50000
    for _ in range(101):
        f.update(stamp,(0,0,1,0,0,90));stamp=(stamp+10000)&0xffffffff
    assert angles(f.q)[2]==pytest.approx(90,abs=.1)
    assert f.gaps==0
    f.reference=f.q;assert f.displayed()==pytest.approx((0,0,0),abs=1e-6)
    f.update((f.stamp+200000)&0xffffffff,(0,0,1,0,0,90));assert f.gaps==1

def test_gravity_initialization_and_bias():
    f=Orientation();r=math.radians(30)
    f.update(0,(0,math.sin(r),math.cos(r),0,0,0))
    assert angles(f.q)[0]==pytest.approx(30)
    samples=[(i*.01,(0,0,1,.3,-.2,.1)) for i in range(300)]
    assert stationary_bias(samples)==pytest.approx((.3,-.2,.1))
    samples[30]=(samples[30][0],(.2,0,1,0,0,0))
    with pytest.raises(ValueError):stationary_bias(samples)

def test_bias_calibration_rejects_gaps_and_motion():
    samples=[(i*.01,(0,0,1,0,0,0)) for i in range(300)]
    samples[100]=(1.001,samples[100][1]);samples[101]=(1.09,samples[101][1])
    with pytest.raises(ValueError):stationary_bias(samples)
    with pytest.raises(ValueError):stationary_bias([(i*.01,(0,0,1,10,0,0)) for i in range(300)])

def test_transport_logs_commands_and_gates_heartbeat(monkeypatch,tmp_path):
    import json
    import time
    import app
    writes=[]
    class Serial:
        in_waiting=0
        def __init__(self,*args,**kwargs):pass
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def write(self,data):writes.append(data.decode().strip())
        def read(self,n):time.sleep(.005);return b''
    monkeypatch.setattr(app.serial,'Serial',Serial)
    monkeypatch.setattr(app,'DATA',tmp_path)
    link=app.Link('FAKE',defaults())
    try:
        deadline=time.monotonic()+1
        while 'PING' not in writes and time.monotonic()<deadline:time.sleep(.01)
        assert writes[:2]==['STOP','HELLO'] and 'PING' in writes
        link.ui_alive=time.monotonic()-1
        count=writes.count('PING');time.sleep(.3)
        assert writes.count('PING')==count # Frozen GUI must not keep motors armed.
        link.send('CONFIG 0 1500 1 0 1400 1600 0')
        deadline=time.monotonic()+1
        while not any(x.startswith('CONFIG') for x in writes) and time.monotonic()<deadline:time.sleep(.01)
        assert not any(x.startswith(('ARM','JOG','STEP')) for x in writes)
    finally:
        link.stop.set();link.thread.join(timeout=1)
    assert not link.thread.is_alive() and writes[-1]=='STOP'
    log=[json.loads(x) for x in link.path.read_text().splitlines()]
    assert log[0]['kind']=='config_snapshot'
    assert any(r['kind']=='tx' and r['value'].startswith('CONFIG') for r in log)
