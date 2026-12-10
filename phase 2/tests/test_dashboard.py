import copy
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from protocol import *
from app import Link, Dashboard

class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.record={'version':1,'compat':COMPAT,'axes':'right,forward,up',
                     'units':'gyro:deg/s;gravity:m/s2','bias':[.1,-.2,.3],'gravity':[0,0,9.80665]}
    def test_roundtrip(self):
        self.assertTrue(restore_command(calibration_file(self.record)).startswith('restore 1 27020002 '))
    def test_corruption(self):
        doc=calibration_file(self.record);doc['calibration']['bias'][0]=1
        with self.assertRaises(ValueError):restore_command(doc)
    def test_invalid_calibrations(self):
        for key,value in [('version',2),('compat',0),('axes','up,left,forward'),('bias',[float('nan'),0,0]),('gravity',[0,0,0]),('gravity',[9.8,0,0])]:
            c=copy.deepcopy(self.record);c[key]=value
            with self.assertRaises(ValueError):validate_calibration(c)
    def test_settings(self):
        values=[25,1.2,.6,5,20,4,.5,.025]
        self.assertTrue(settings_command(values).startswith('set '))
        self.assertTrue(settings_command(values,save=True).startswith('set_save '))
        self.assertNotIn('ki', FIELDS)
        self.assertNotIn('kv', FIELDS)
        self.assertNotIn('kx', FIELDS)
        self.assertEqual(UNITS[2], 'm/s')
        maximum=values.copy();maximum[4]=50
        self.assertTrue(settings_command(maximum).startswith('set '))
        maximum[4]=50.01
        with self.assertRaises(ValueError):settings_command(maximum)
        for index,value in [(0,float('nan')),(1,51),(2,2),(3,-1),(5,25),(6,0)]:
            bad=values.copy();bad[index]=value
            with self.assertRaises(ValueError):settings_command(bad)
    def test_control_summary_and_legacy_settings(self):
        text=control_summary(dict(error_deg=-.17,p_accel=-.03))
        self.assertIn('angle I: DISABLED',text)
        self.assertIn('error (deg)=-0.17',text)
        self.assertIn('position hold: DISABLED',text)
        self.assertNotIn('return',text)
        with self.assertRaises(ValueError):settings_command([10,0,.7,.35,3,20,3,.5,.005])

    def test_frame_validation(self):
        for text in ('arm\nstop','a'*255,''):
            with self.assertRaises(ValueError):encode(text)
    def test_arm_gate(self):
        t=dict(mode='balance',calibrated=True,healthy=True,armed=False,pending=False,servo_pwm_ready=True,firmware='phase2-5',testing=False)
        self.assertTrue(may_arm(t,.1))
        self.assertTrue(may_arm(dict(t,verified=False),.1))
        for key,value in [('calibrated',False),('healthy',False),('mode','calibration'),('armed',True),('pending',True),('testing',True),('servo_pwm_ready',False),('firmware','balance-diag-1'),('firmware','phase2-1'),('firmware','phase2-2'),('firmware','phase2-3'),('firmware','phase2-4')]:
            bad=t.copy();bad[key]=value;self.assertFalse(may_arm(bad,.1))
        self.assertFalse(may_arm(t,.5))
    def test_manual_pitch_target_arm_gate(self):
        t=dict(mode='balance',calibrated=False,manual_target=True,healthy=True,armed=False,
               pending=False,servo_pwm_ready=True,firmware='phase2-5',testing=False)
        self.assertTrue(may_arm(t,.1))
        self.assertFalse(may_arm(dict(t,healthy=False),.1))
        self.assertFalse(may_arm(dict(t,manual_target=False),.1))
        text=control_summary(dict(target_deg=5.5,target_source='manual',gyro_bias_calibrated=False))
        self.assertIn('5.5 deg (manual)',text)
        self.assertIn('gyro bias calibrated: False',text)

    def test_commission_commands(self):
        self.assertEqual(wheel_test_command(0,150),'test 0 150')
        self.assertEqual(wheel_test_command(1,-200),'test 1 -200')
        self.assertEqual(directions_command(True,False),'directions 1 0')
        for wheel,hz in [(2,100),(0,0),(0,201),(1,-201),(0,float('nan'))]:
            with self.assertRaises(ValueError):wheel_test_command(wheel,hz)
        old=copy.deepcopy(self.record);old['compat']=27020001
        with self.assertRaises(ValueError):validate_calibration(old)

    def test_explicit_direction_save(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        d=SimpleNamespace(require_disarmed=Mock(return_value=True),action=Mock(),
                          left_invert=Mock(),right_invert=Mock())
        d.left_invert.get.return_value=False;d.right_invert.get.return_value=True
        Dashboard.save_directions(d)
        d.action.assert_called_once_with('directions 0 1')

    def test_missing_telemetry_diagnostics(self):
        from itertools import count
        for raw,expected in [(b'A=(0,0,9.8)\n','Non-JSON'),(b'','No serial bytes')]:
            link=Link();link.running=True;link.ui_alive=1e9
            class Device:
                def __enter__(self):return self
                def __exit__(self,*args):pass
                def write(self,data):pass
                def read(self,n):
                    link.disconnect_requested=True
                    return raw
            with patch('app.serial.Serial',return_value=Device()), patch('app.time.monotonic',side_effect=count(1,2)):
                link.worker('FAKE')
            events=[]
            while not link.incoming.empty():events.append(link.incoming.get())
            self.assertTrue(any(expected in e.get('message','') for e in events),events)

    def test_save_ignores_unrelated_events(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        d=SimpleNamespace(settings_save_pending=True,save_after_apply=True,
                          action=Mock(return_value=True),settings_result='Saving')
        Dashboard.settings_event(d,'directions saved',1)
        self.assertTrue(d.save_after_apply);d.action.assert_not_called()
        Dashboard.settings_event(d,'settings applied (RAM)',2)
        d.action.assert_called_once_with('save_settings')
        self.assertTrue(d.settings_save_pending)
        Dashboard.settings_event(d,'settings saved',3)
        self.assertFalse(d.settings_save_pending)
        self.assertIn('confirmed',d.settings_result)

    def test_save_reports_failure(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        d=SimpleNamespace(settings_save_pending=True,save_after_apply=False,action=Mock())
        Dashboard.settings_event(d,'settings save failed: NVS write/readback',1)
        self.assertFalse(d.settings_save_pending)
        self.assertIn('failed',d.settings_result)

    def test_save_uses_atomic_when_supported(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        for atomic in (True,False):
            d=SimpleNamespace(require_disarmed=Mock(return_value=True),settings_save_pending=False,
                telemetry={'atomic_settings_save':atomic},action=Mock(return_value=True),
                entries=[Mock() for _ in range(8)])
            for e,v in zip(d.entries,[18,.8,.35,3,29,8,.5,.005]):e.get.return_value=str(v)
            Dashboard.apply(d,True)
            self.assertTrue(d.action.call_args[0][0].startswith('set_save ' if atomic else 'set '))
            self.assertEqual(d.save_after_apply,not atomic)
            self.assertTrue(d.settings_save_pending)

    def test_height_command_bounds(self):
        self.assertEqual(height_command(1250),'height 1250')
        self.assertEqual(height_command(1750),'height 1750')
        for value in (1249,1751,1500.5,True):
            with self.assertRaises(ValueError):height_command(value)

    def test_height_latest_value_and_stale_cancellation(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        t=dict(firmware='phase2-5',height_control=True,height_available=True,healthy=True,
               servo_pwm_ready=True,mode='balance',testing=False,pending=False)
        d=SimpleNamespace(telemetry=t,link=SimpleNamespace(running=True,send=Mock()),
            received=10,height_pending=1250,height_last_send=0,height_scale=Mock(),height_status=Mock())
        Dashboard.service_height(d,10.1)
        d.link.send.assert_called_once_with('height 1250')
        self.assertIsNone(d.height_pending)
        d.height_pending=1750;Dashboard.service_height(d,10.15)
        self.assertEqual(d.link.send.call_count,1) # <=10 Hz
        Dashboard.service_height(d,10.5)
        self.assertIsNone(d.height_pending) # Drop stale motion; do not replay on reconnect.
        self.assertEqual(d.link.send.call_count,1)

    def test_move_command_bounds(self):
        self.assertEqual(move_command(5),'move 5')
        for v in (0,50.1,float('nan'),True):
            with self.assertRaises(ValueError):move_command(v)
        self.assertEqual(move_command(50),'move 50')

    def test_move_ready_requires_rest_and_no_other_motion(self):
        from types import SimpleNamespace
        t=dict(firmware='phase2-5',move_control=True,armed=True,healthy=True,
               servo_pwm_ready=True,command_mps=0,error_deg=0)
        d=SimpleNamespace(telemetry=t,received=10,link=SimpleNamespace(running=True))
        self.assertTrue(Dashboard.travel_ready(d,10.1))
        for k,v in [('armed',False),('move_active',True),('command_mps',.1),('move_control',False)]:
            d.telemetry=dict(t,**{k:v});self.assertFalse(Dashboard.travel_ready(d,10.1))
        d.telemetry=t;self.assertFalse(Dashboard.travel_ready(d,10.5))

    def test_backward_move_and_servo_speed(self):
        self.assertEqual(move_command(-5),'move -5')
        self.assertEqual(servo_speed_command(300),'height_speed 300')
        for v in (9,501,150.5,True):
            with self.assertRaises(ValueError):servo_speed_command(v)

    def test_settings_require_compatible_disarmed_firmware(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        d=SimpleNamespace(require_disarmed=Mock(return_value=False), action=Mock())
        Dashboard.apply(d,False)
        d.action.assert_not_called()

    def test_stop_clears_pending_arm(self):
        link=Link();link.send('arm');link.send('stop')
        self.assertIsNone(link.pending);self.assertTrue(link.stop_requested)
    def test_no_command_queue(self):
        link=Link();link.send('status')
        with self.assertRaises(ValueError):link.send('arm')
    def test_frozen_ui_stops_worker(self):
        class Device:
            writes=[]
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def write(self,data):self.writes.append(data)
        link=Link();link.running=True;link.ui_alive=time.monotonic()-1
        with patch('app.serial.Serial',return_value=Device()):link.worker('FAKE')
        self.assertEqual(Device.writes,[b'stop\n']);self.assertFalse(link.running)
    def test_disconnect_discards_arm(self):
        class Device:
            writes=[]
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def write(self,data):self.writes.append(data)
        link=Link();link.send('arm');link.disconnect_requested=True
        with patch('app.serial.Serial',return_value=Device()):link.worker('FAKE')
        self.assertEqual(Device.writes,[b'stop\n'])

if __name__=='__main__':unittest.main()
