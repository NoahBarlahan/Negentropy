from pathlib import Path
import copy,json,sys
import pytest

HERE=Path(__file__).resolve()
MODULES=HERE.parents[2]/'dashboard'
if not MODULES.exists(): MODULES=HERE.parent
sys.path.insert(0,str(MODULES))
from robot_store import defaults,save,load,revision,header,record_run,validate
from bench_link import parse_imu,stationary_summary


def test_measured_geometry_is_not_confused_with_shin_length():
    c=defaults()
    assert c['geometry']['thigh_length_mm']==pytest.approx(66.3194)
    assert c['geometry']['knee_axis_height_mm']==pytest.approx(41.3766)
    assert c['geometry']['shin_length_mm'] is None
    assert 'WALKING_ENABLED = false' in header(c)
    assert 'SHIN_LENGTH_MM = NAN' in header(c)


def test_history_conflicts_and_trial_snapshot(tmp_path):
    c=defaults();r=revision(c)
    save(c,'initial',expected=r,data=tmp_path)
    c['servos']['left_hip']['zero_us']=1510
    rec=save(c,'zero change',expected=r,data=tmp_path)
    assert load(tmp_path)['servos']['left_hip']['zero_us']==1510
    assert len(list((tmp_path/'settings_history').glob('*.json')))==2
    with pytest.raises(ValueError,match='another window'): save(defaults(),expected=r,data=tmp_path)
    key=record_run('t_ms,pitch_deg\n0,1\n',c,{'scope':'test fixture'},data=tmp_path)
    c['pid']['pitch']['kp']=4
    recorded=json.loads((tmp_path/'runs'/(key+'.json')).read_text())
    assert recorded['settings']['pid']['pitch']['kp']==0
    assert recorded['revision']==rec['revision']


@pytest.mark.parametrize('change',[lambda c:c['servos']['left_hip'].update(zero_us=2200),
    lambda c:c['pid']['pitch'].update(kp=float('nan')),
    lambda c:c['servos']['left_knee'].update(calibrated=True),
    lambda c:c['geometry'].update(shin_length_mm=-1)])
def test_invalid_settings_rejected(change):
    c=defaults();change(c)
    with pytest.raises(ValueError): validate(c)


def test_protocol_and_stationary_heuristic():
    row=parse_imu('IMU,100,0,0,1,0,0,0,0,0')
    assert stationary_summary([row]*50)['stationary_check']=='PLAUSIBLE'
    assert parse_imu('READY BENCH_V1') is None
    assert parse_imu('IMU,0,nan,0,1,0,0,0,0,0') is None
    assert parse_imu('IMU,0,0') is None
    bad=copy.deepcopy(row);bad['az_g']=0
    assert stationary_summary([bad]*50)['stationary_check']!='PLAUSIBLE'
    assert stationary_summary([])['stationary_check']=='INSUFFICIENT DATA'


def test_bench_dashboard_starts_without_hardware(monkeypatch,tmp_path):
    from streamlit.testing.v1 import AppTest
    import robot_store
    monkeypatch.setattr(robot_store,'load',lambda:defaults())
    monkeypatch.setattr(robot_store,'DATA',tmp_path)
    app=AppTest.from_file(str(MODULES/'bench_dashboard.py'),default_timeout=60).run()
    assert not app.exception
    assert app.number_input(key='bench_shin_length_mm').value is None
    assert any('No gains are sent' in caption.value for caption in app.caption)
    assert not list(tmp_path.iterdir())


def test_dashboard_save_and_reload_candidate_gains(monkeypatch,tmp_path):
    from streamlit.testing.v1 import AppTest
    import robot_store
    original_load=robot_store.load;original_save=robot_store.save
    monkeypatch.setattr(robot_store,'load',lambda *args,**kwargs:original_load(tmp_path))
    monkeypatch.setattr(robot_store,'save',lambda c,note='',expected=None:original_save(c,note,expected,data=tmp_path))
    monkeypatch.setattr(robot_store,'DATA',tmp_path)
    app=AppTest.from_file(str(MODULES/'bench_dashboard.py'),default_timeout=60).run()
    app.number_input(key='pitchkp').set_value(1.25)
    next(b for b in app.button if b.label=='Save settings & history').click().run()
    assert not app.exception
    assert original_load(tmp_path)['pid']['pitch']['kp']==1.25
    assert len(list((tmp_path/'settings_history').glob('*.json')))==1
    fresh=AppTest.from_file(str(MODULES/'bench_dashboard.py'),default_timeout=60).run()
    assert not fresh.exception
    assert fresh.number_input(key='pitchkp').value==1.25
