import copy
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from protocol import *
from app import Link

class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.record={'version':1,'compat':COMPAT,'axes':'forward,left,up',
                     'units':'gyro:deg/s;gravity:m/s2','bias':[.1,-.2,.3],'gravity':[0,0,9.80665]}
    def test_roundtrip(self):
        self.assertTrue(restore_command(calibration_file(self.record)).startswith('restore 1 27020001 '))
    def test_corruption(self):
        doc=calibration_file(self.record);doc['calibration']['bias'][0]=1
        with self.assertRaises(ValueError):restore_command(doc)
    def test_invalid_calibrations(self):
        for key,value in [('version',2),('compat',0),('axes','up,left,forward'),('bias',[float('nan'),0,0]),('gravity',[0,0,0]),('gravity',[9.8,0,0])]:
            c=copy.deepcopy(self.record);c[key]=value
            with self.assertRaises(ValueError):validate_calibration(c)
    def test_settings(self):
        values=[25,0,1.2,.6,5,20,4,.5,.025]
        self.assertTrue(settings_command(values).startswith('set '))
        for index,value in [(0,float('nan')),(3,2),(6,25),(7,0)]:
            bad=values.copy();bad[index]=value
            with self.assertRaises(ValueError):settings_command(bad)
    def test_frame_validation(self):
        for text in ('arm\nstop','a'*255,''):
            with self.assertRaises(ValueError):encode(text)
    def test_arm_gate(self):
        t=dict(mode='balance',calibrated=True,healthy=True,armed=False,pending=False)
        self.assertTrue(may_arm(t,.1))
        for key,value in [('calibrated',False),('healthy',False),('mode','calibration'),('armed',True),('pending',True)]:
            bad=t.copy();bad[key]=value;self.assertFalse(may_arm(bad,.1))
        self.assertFalse(may_arm(t,.5))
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
