"""Run: python dashboard/app.py. Local USB GUI; no web/cloud service."""
import csv
import json
import queue
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
from serial.tools import list_ports
from protocol import (FIELDS, LIMITS, UNITS, settings_command, calibration_file,
                      restore_command, encode, may_arm, wheel_test_command, directions_command, control_summary, height_command, move_command, servo_speed_command)

ROOT = Path(__file__).resolve().parents[1]

class Link:
    """One pending action, expires in 250ms. Stop supersedes it. No motion queue."""
    def __init__(self):
        self.incoming = queue.Queue(maxsize=200)
        self.lock = threading.Lock()
        self.pending = None
        self.stop_requested = False
        self.disconnect_requested = False
        self.ui_alive = time.monotonic()
        self.running = False

    def send(self, command):
        encode(command)
        with self.lock:
            if command in ('stop','disarm'):
                self.stop_requested = True
                self.pending = None
            elif self.pending is not None:
                raise ValueError('Wait for the previous action to be sent')
            else:
                self.pending = (time.monotonic(), command)

    def emit(self, item):
        try: self.incoming.put_nowait(item)
        except queue.Full: pass

    def worker(self, port):
        try:
            # Opening USB serial can reset an ESP32. Firmware always boots disarmed.
            with serial.Serial(port,115200,timeout=.02,write_timeout=.1) as device:
                buffer = b''
                last_ping = 0
                last_diagnostic=time.monotonic();last_rx=last_diagnostic;last_telemetry=last_diagnostic
                rejected=0;preview=''
                while True:
                    now = time.monotonic()
                    with self.lock:
                        stop = self.stop_requested
                        close = self.disconnect_requested
                        self.stop_requested = False
                        pending = self.pending
                        self.pending = None
                    if stop or close:
                        device.write(encode('stop'))
                        pending = None
                    if close: break
                    if now-self.ui_alive > .5:
                        device.write(encode('stop'))
                        break
                    if now-last_ping > .2:
                        device.write(encode('ping'))
                        last_ping = now
                    if pending and now-pending[0] < .25:
                        device.write(encode(pending[1]))
                    elif pending:
                        self.emit({'type':'event','message':'Expired unsent action; retry explicitly'})
                    chunk=device.read(2048)
                    if chunk:last_rx=time.monotonic()
                    buffer += chunk
                    while b'\n' in buffer:
                        frame, buffer = buffer.split(b'\n',1)
                        try:
                            item=json.loads(frame)
                            if isinstance(item,dict):
                                if item.get('type')=='telemetry':last_telemetry=time.monotonic()
                                self.emit(item)
                        except (ValueError,UnicodeError):
                            rejected+=1;preview=repr(frame[:160])
                    check=time.monotonic()
                    if check-last_telemetry>2 and check-last_diagnostic>2:
                        if check-last_rx>2:
                            detail=f'No serial bytes arriving on {port}. Check selected port, cable and running firmware.'
                        elif rejected:
                            detail=f'Serial bytes arriving, but no dashboard telemetry. Non-JSON lines={rejected}; latest={preview}. A standalone IMU/motor test cannot drive this dashboard.'
                        else:
                            detail='Serial bytes arriving but no telemetry messages. Check firmware and its startup output.'
                        self.emit({'type':'event','message':detail});last_diagnostic=check
                    if len(buffer)>4096: buffer=b''
        except Exception as exc:
            self.emit({'type':'event','message':f'Connection ended: {exc}'})
        finally:
            self.running=False
            self.emit({'type':'closed'})

class Dashboard:
    def __init__(self, root):
        self.root=root
        self.link=None
        self.telemetry={}
        self.received=0
        self.history=deque(maxlen=400)
        self.log=None
        self.save_after_apply=False
        self.save_requested=0
        self.settings_save_pending=False
        self.settings_result=''
        self.populate=True
        self.height_pending=None
        self.height_last_send=0
        self.height_sync=False
        self.move_waiting=False
        self.move_requested=0
        self.keys_down=set()
        root.title('Negentropy Phase 2 - PD balancing bench')
        root.geometry('1180x980')
        top=ttk.Frame(root);top.pack(fill='x',padx=10,pady=6)
        self.port=tk.StringVar()
        self.ports=ttk.Combobox(top,textvariable=self.port,width=25);self.ports.pack(side='left')
        for label,fn in [('Refresh',self.refresh),('Connect',self.connect),('Disconnect',self.disconnect)]:
            ttk.Button(top,text=label,command=fn).pack(side='left',padx=3)
        tk.Button(top,text='STOP / DISARM',bg='#b00020',fg='white',command=lambda:self.action('stop')).pack(side='right')
        self.state=tk.StringVar(value='Disconnected — wheel motor power OFF for calibration')
        ttk.Label(root,textvariable=self.state,wraplength=1020).pack(fill='x',padx=10)
        self.live=tk.StringVar();ttk.Label(root,textvariable=self.live,font=('Consolas',10),wraplength=1150).pack(fill='x',padx=10,pady=5)
        row=ttk.Frame(root);row.pack(fill='x',padx=10)
        for label,fn in [('Arm balance',self.arm),('Calibrate',lambda:self.confirm('Hold the robot STILL to measure gyro bias. The manual +5.5 deg pitch target stays unchanged. Start calibration?', 'calibrate')),
                         ('Save calibration',lambda:self.action('save_cal')),('Cancel',lambda:self.action('cancel')),
                         ('Export calibration',lambda:self.action('export')),('Restore file',self.restore),
                         ('Clear calibration',lambda:self.confirm('Delete calibration from ESP32 flash?', 'clear_cal'))]:
            ttk.Button(row,text=label,command=fn).pack(side='left',padx=2)
        ttk.Label(root,text='Calibration: wheel power OFF. Balance needs wheel contact and freedom to tilt; lifted-wheel checks use Left/Right tests. No wheel encoders.').pack(pady=5)
        commissioning=ttk.LabelFrame(root,text='Commissioning — support robot, lift wheels; each test lasts at most 1 second')
        commissioning.pack(fill='x',padx=10,pady=5)
        self.left_invert=tk.BooleanVar();self.right_invert=tk.BooleanVar()
        ttk.Checkbutton(commissioning,text='Invert left',variable=self.left_invert).grid(row=0,column=0)
        ttk.Checkbutton(commissioning,text='Invert right',variable=self.right_invert).grid(row=0,column=1)
        ttk.Button(commissioning,text='Save directions',command=self.save_directions).grid(row=0,column=2)
        for wheel,name in ((0,'Left'),(1,'Right')):
            ttk.Button(commissioning,text=name+' + test',command=lambda w=wheel:self.wheel_test(w,150)).grid(row=1,column=wheel*2)
            ttk.Button(commissioning,text=name+' - test',command=lambda w=wheel:self.wheel_test(w,-150)).grid(row=1,column=wheel*2+1)
        self.commission_state=tk.StringVar()
        ttk.Label(commissioning,textvariable=self.commission_state).grid(row=3,column=0,columnspan=4,sticky='w')
        height_panel=ttk.LabelFrame(root,text='Leg height test - mirrored servo pulses; fixed balance gains')
        height_panel.pack(fill='x',padx=10,pady=4)
        self.height_value=tk.IntVar(value=1500)
        self.height_value.trace_add('write',self.height_changed)
        self.height_scale=tk.Scale(height_panel,from_=1250,to=1750,resolution=5,
            orient='horizontal',variable=self.height_value,length=500,label='Left pulse (us); right = 3000 - left')
        self.height_scale.pack(side='left',fill='x',expand=True,padx=8)
        ttk.Button(height_panel,text='Center 1500',command=lambda:self.height_value.set(1500)).pack(side='left',padx=6)
        self.height_status=tk.StringVar(value='Connect to height-capable firmware. Starts at 1500/1500 us.')
        ttk.Label(height_panel,textvariable=self.height_status,wraplength=340).pack(side='left',padx=6)
        key_panel=ttk.Frame(root);key_panel.pack(fill='x',padx=10)
        self.reverse_height_keys=tk.BooleanVar(value=False)
        ttk.Checkbutton(key_panel,text='Reverse height keys',variable=self.reverse_height_keys).pack(side='left')
        ttk.Label(key_panel,text='Servo speed (us/s):').pack(side='left',padx=6)
        self.servo_speed=tk.StringVar(value='100')
        ttk.Spinbox(key_panel,from_=10,to=500,increment=10,textvariable=self.servo_speed,width=7).pack(side='left')
        ttk.Button(key_panel,text='Set speed',command=self.set_servo_speed).pack(side='left',padx=6)
        ttk.Label(key_panel,text='Up/Down: height | Right/Left: forward/back (armed)').pack(side='left',padx=8)
        travel_panel=ttk.LabelFrame(root,text='Slow forward move - step-estimated distance; balance stays active')
        travel_panel.pack(fill='x',padx=10,pady=4)
        ttk.Label(travel_panel,text='Distance per click (cm):').pack(side='left',padx=6)
        self.move_distance=tk.StringVar(value='5')
        ttk.Spinbox(travel_panel,from_=1,to=50,increment=1,textvariable=self.move_distance,width=7).pack(side='left')
        self.move_button=ttk.Button(travel_panel,text='Move forward',command=self.move_forward)
        self.move_button.pack(side='left',padx=8)
        self.move_status=tk.StringVar(value='Arm and settle before moving. One move at a time.')
        ttk.Label(travel_panel,textvariable=self.move_status,wraplength=650).pack(side='left',padx=6)
        panel=ttk.LabelFrame(root,text='Settings — changes require disarm; Apply temporarily = RAM; Save to robot = retain after restart/upload')
        panel.pack(fill='x',padx=10,pady=6)
        self.control=tk.StringVar()
        ttk.Label(root,textvariable=self.control,wraplength=1150).pack(fill='x',padx=10)
        self.entries=[]
        for i,(name,unit,(lo,hi)) in enumerate(zip(FIELDS,UNITS,LIMITS)):
            col=(i%3)*3;r=i//3
            ttk.Label(panel,text=f'{name} ({unit})').grid(row=r,column=col,sticky='w',padx=5)
            entry=ttk.Entry(panel,width=10);entry.grid(row=r,column=col+1)
            ttk.Label(panel,text=f'{lo}…{hi}').grid(row=r,column=col+2,padx=6)
            self.entries.append(entry)
        ttk.Button(panel,text='Apply temporarily',command=lambda:self.apply(False)).grid(row=4,column=1,pady=5)
        ttk.Button(panel,text='Save to robot',command=lambda:self.apply(True)).grid(row=4,column=4,pady=5)
        ttk.Button(panel,text='Toggle CSV log',command=self.logging).grid(row=4,column=7,pady=5)
        self.settings_status=tk.StringVar(value='Connect to load settings from the robot.')
        ttk.Label(root,textvariable=self.settings_status,wraplength=1150).pack(fill='x',padx=10)
        self.canvas=tk.Canvas(root,height=260,bg='#101b28');self.canvas.pack(fill='both',expand=True,padx=10)
        ttk.Label(root,text='Plot: blue = pitch error (deg); orange = commanded speed x20 (m/s); green = pitch rate (deg/s). Last 40 s; scale +/-30.').pack()
        self.events=tk.Text(root,height=7,state='disabled');self.events.pack(fill='x',padx=10,pady=6)
        root.bind('<KeyPress>',self.arrow_press)
        root.bind('<KeyRelease>',self.arrow_release)
        # Override Scale's own arrow bindings before its class binding runs.
        for key in ('Up','Down','Left','Right'):
            self.height_scale.bind('<KeyPress-'+key+'>',self.arrow_press)
        root.bind('<FocusOut>',lambda event:self.keys_down.clear())
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.refresh();self.tick()

    def refresh(self):
        ports=[p.device for p in list_ports.comports()]
        self.ports['values']=ports
        if ports and not self.port.get():self.port.set(ports[0])

    def connect(self):
        if self.link and self.link.running:return
        if not self.port.get():return
        self.link=Link();self.link.running=True
        self.received=0;self.telemetry={};self.populate=True;self.save_after_apply=False;self.settings_save_pending=False;self.settings_result='';self.height_pending=None;self.move_waiting=False
        threading.Thread(target=self.link.worker,args=(self.port.get(),),daemon=True).start()

    def disconnect(self):
        self.keys_down.clear()
        self.move_waiting=False
        self.height_pending=None
        if self.link:
            with self.link.lock:
                self.link.disconnect_requested=True;self.link.pending=None
        self.save_after_apply=False;self.settings_save_pending=False;self.settings_result='Disconnected; save state not confirmed.'

    def action(self,cmd):
        try:
            if not self.link or not self.link.running:raise ValueError('Connect first')
            if cmd in ('stop','disarm'):
                self.save_after_apply=False;self.settings_save_pending=False;self.height_pending=None;self.move_waiting=False
            self.link.send(cmd)
            return True
        except Exception as exc:
            messagebox.showerror('Command',str(exc))
            return False

    def confirm(self,text,command):
        if messagebox.askyesno('Confirm',text):self.action(command)

    def arm(self):
        if not may_arm(self.telemetry,time.monotonic()-self.received):
            messagebox.showerror('Arm', f"Cannot arm. Expected firmware phase2-5; connected: {self.telemetry.get('firmware','unknown')}. Check the pitch target, IMU health, servo PWM, and fresh telemetry. Upload Phase 2 balance firmware if the version differs.");return
        self.confirm('Robot supported and area clear? Arm motors?', 'arm')

    def require_disarmed(self):
        if (time.monotonic()-self.received >= .3 or self.telemetry.get('armed') is not False
                or self.telemetry.get('testing') or self.telemetry.get('firmware') != 'phase2-5'):
            messagebox.showerror('Commissioning','Need fresh disarmed Phase 2 telemetry; STOP an active test first.')
            return False
        return True

    def wheel_test(self,wheel,hz):
        if self.require_disarmed():
            self.confirm('Robot physically supported, BOTH wheels lifted? Shared enable energizes both drivers.',wheel_test_command(wheel,hz))

    def save_directions(self):
        if self.require_disarmed():
            self.action(directions_command(self.left_invert.get(),self.right_invert.get()))

    def apply(self,save):
        if not self.require_disarmed():return
        if self.settings_save_pending:
            messagebox.showerror('Settings','Wait for the pending save to finish.');return
        try:
            atomic=save and self.telemetry.get('atomic_settings_save') is True
            cmd=settings_command([float(e.get()) for e in self.entries],save=atomic)
            self.save_after_apply=save and not atomic
            self.settings_save_pending=save;self.save_requested=time.monotonic()
            self.settings_result='Saving to robot...' if save else 'Temporary settings requested; use Save to robot to keep them.'
            if not self.action(cmd):
                self.save_after_apply=False;self.settings_save_pending=False
                self.settings_result='Settings command was not sent.'
        except ValueError as exc:messagebox.showerror('Settings',str(exc))

    def settings_event(self,msg,now):
        if not self.settings_save_pending:return
        # Legacy firmware: ignore unrelated events while waiting for SET ack.
        if self.save_after_apply and msg=='settings applied (RAM)':
            self.save_after_apply=False
            if not self.action('save_settings'):
                self.settings_save_pending=False;self.settings_result='Save command was not sent.'
        elif msg=='settings saved':
            self.save_after_apply=False;self.settings_save_pending=False
            self.settings_result='Save confirmed by robot.'
        elif msg.startswith(('settings save failed','NVS write failed','rejected')):
            self.save_after_apply=False;self.settings_save_pending=False
            self.settings_result='Save failed: '+msg

    def height_changed(self,*_):
        if self.height_sync:return
        self.height_pending=self.height_value.get()

    def service_height(self,now):
        t=self.telemetry
        live=(self.link and self.link.running and now-self.received<.3 and
              t.get('firmware')=='phase2-5' and t.get('height_control') is True and t.get('height_available') is True and
              t.get('healthy') is True and t.get('servo_pwm_ready') is True and
              t.get('mode')=='balance' and not t.get('testing') and not t.get('pending'))
        self.height_scale.configure(state='normal' if live else 'disabled')
        if not live:
            self.height_pending=None
            self.height_status.set('Slider paused: need healthy live height firmware; no test/calibration.')
            return
        self.height_status.set(f"Command L/R: {t.get('left_servo_us','?')}/{t.get('right_servo_us','?')} us | target: {t.get('height_target_left_us','?')}/{t.get('height_target_right_us','?')} us | ramp: {t.get('height_speed_us_s','?')} us/s")
        if self.height_pending is not None and now-self.height_last_send>=.1:
            try:self.link.send(height_command(self.height_pending))
            except ValueError:return  # Preserve other pending actions; retry latest value.
            self.height_pending=None;self.height_last_send=now

    def travel_ready(self,now):
        t=self.telemetry
        return bool(self.link and self.link.running and now-self.received<.3 and
            t.get('firmware')=='phase2-5' and t.get('move_control') is True and
            t.get('armed') is True and t.get('healthy') is True and
            t.get('servo_pwm_ready') is True and not t.get('move_active') and
            not t.get('testing') and not t.get('pending') and
            abs(t.get('command_mps',999))<=.005 and abs(t.get('error_deg',999))<=3)

    def move_forward(self,direction=1):
        now=time.monotonic()
        if self.move_waiting or not self.travel_ready(now):return
        try:cmd=move_command(abs(float(self.move_distance.get()))*direction)
        except ValueError as exc:messagebox.showerror('Move forward',str(exc));return
        if self.action(cmd):
            self.move_waiting=True;self.move_requested=now
            self.move_button.configure(state='disabled')

    def service_travel(self,now):
        t=self.telemetry
        if t.get('move_active') or not self.link or not self.link.running or now-self.received>.5:
            self.move_waiting=False
        if self.move_waiting and now-self.move_requested>5:
            self.move_waiting=False;self.note('Move not confirmed; no automatic retry.')
        self.move_button.configure(state='normal' if self.travel_ready(now) and not self.move_waiting else 'disabled')
        if t.get('move_active'):
            self.move_status.set(f"{t.get('move_state','moving')}: estimated {100*t.get('move_est_m',0):.1f} / {100*t.get('move_goal_m',0):.1f} cm")
        elif self.move_waiting:self.move_status.set('Waiting for robot acknowledgement; no queued moves.')
        else:self.move_status.set(f"{t.get('move_state','idle')} | Arm and settle to move. Distance is estimated; no encoders.")

    def arrow_press(self,event):
        key=event.keysym
        if key not in ('Up','Down','Left','Right'):return
        if event.widget.winfo_class() in ('Entry','TEntry','Spinbox','TSpinbox','Text','TCombobox'):return
        if key in ('Left','Right'):
            if key in self.keys_down:return 'break'
            self.keys_down.add(key)
            if self.telemetry.get('arrow_control') is True:self.move_forward(1 if key=='Right' else -1)
        else:
            if str(self.height_scale.cget('state'))!='normal':return 'break'
            direction=1 if key=='Up' else -1
            if self.reverse_height_keys.get():direction=-direction
            self.height_value.set(max(1250,min(1750,self.height_value.get()+direction*5)))
        return 'break'

    def arrow_release(self,event):
        self.keys_down.discard(event.keysym)

    def set_servo_speed(self):
        if not self.link or not self.link.running or time.monotonic()-self.received>=.3:return
        if self.telemetry.get('arrow_control') is not True:return
        try:cmd=servo_speed_command(int(self.servo_speed.get()))
        except ValueError as exc:messagebox.showerror('Servo speed',str(exc));return
        self.action(cmd)

    def restore(self):
        path=filedialog.askopenfilename(initialdir=ROOT,filetypes=[('JSON','*.json')])
        if not path:return
        try:
            cmd=restore_command(json.loads(Path(path).read_text()))
            if messagebox.askyesno('Restore','Overwrite saved ESP32 calibration with this verified file?'):self.action(cmd)
        except Exception as exc:messagebox.showerror('Restore',str(exc))

    def note(self,text):
        self.events.configure(state='normal');self.events.insert('end',text+'\n')
        if int(self.events.index('end-1c').split('.')[0])>100:self.events.delete('1.0','20.0')
        self.events.see('end');self.events.configure(state='disabled')

    def logging(self):
        if self.log:self.log.close();self.log=None;self.note('CSV logging stopped');return
        path=ROOT/'logs';path.mkdir(exist_ok=True)
        self.log=(path/(datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')).open('w',newline='')
        self.writer=csv.writer(self.log)
        self.writer.writerow(['utc','armed','pitch_deg','target_deg','rate_dps','command_mps','dt_ms','age_ms','errors','late','testing','test_wheel','left_step_hz','right_step_hz','right_servo_us','left_servo_us','read_us','control_us','max_read_us','max_control_us','max_sample_gap_us','command_accel','saturated','error_deg','p_accel','d_accel','requested_accel','angle_i_enabled','position_hold_enabled','move_active','move_state','move_goal_m','move_est_m','move_lean_deg','motion_accel'])
        self.note('CSV logging started')

    def tick(self):
        now=time.monotonic()
        if self.link:
            self.link.ui_alive=now
            for _ in range(100):
                try:item=self.link.incoming.get_nowait()
                except queue.Empty:break
                kind=item.get('type')
                if kind=='telemetry':
                    self.telemetry=item;self.received=now
                    self.history.append((now,item['pitch_deg']-item['target_deg'],item['command_mps']*20,item['rate_dps']))
                    if self.populate and item.get('firmware')=='phase2-5':
                        for e,v in zip(self.entries,item['settings']):e.delete(0,'end');e.insert(0,str(v))
                        self.left_invert.set(item.get('left_inverted',False));self.right_invert.set(item.get('right_inverted',False))
                        self.height_sync=True
                        self.height_value.set(item.get('height_target_left_us',1500))
                        self.servo_speed.set(str(item.get('height_speed_us_s',100)))
                        self.height_sync=False
                        self.populate=False
                    if self.log:
                        self.writer.writerow([datetime.now(timezone.utc).isoformat(),*[item.get(k,'') for k in ('armed','pitch_deg','target_deg','rate_dps','command_mps','dt_ms','age_ms','errors','late','testing','test_wheel','left_step_hz','right_step_hz','right_servo_us','left_servo_us','read_us','control_us','max_read_us','max_control_us','max_sample_gap_us','command_accel','saturated','error_deg','p_accel','d_accel','requested_accel','angle_i_enabled','position_hold_enabled','move_active','move_state','move_goal_m','move_est_m','move_lean_deg','motion_accel')]])
                elif kind=='event':
                    msg=item.get('message','');self.note(msg)
                    self.settings_event(msg,now)
                    if msg.startswith('move rejected'):self.move_waiting=False
                elif kind=='calibration':
                    try:
                        (ROOT/'calibration.json').write_text(json.dumps(calibration_file(item),indent=2)+'\n')
                        self.note('Saved calibration.json in repository')
                    except Exception as exc:self.note(f'Export failed: {exc}')
                elif kind=='closed':
                    self.move_waiting=False
                    self.height_pending=None
                    self.note('Disconnected; firmware heartbeat watchdog disarms')
                    self.save_after_apply=False;self.settings_save_pending=False
                    self.settings_result='Disconnected; pending saves are not confirmed.'
        t=self.telemetry
        connected=self.link and self.link.running
        stale=now-self.received>.5
        mismatch=connected and t.get('firmware')!='phase2-5'
        self.state.set(f"{'FIRMWARE MISMATCH: upload Phase 2 balance firmware | ' if mismatch else ''}{'CONNECTED' if connected else 'DISCONNECTED'} | {t.get('mode','no telemetry yet')} | {'STALE DATA' if stale else 'LIVE'} | calibrated={t.get('calibrated','?')} | armed={('UNKNOWN' if stale else t.get('armed','?'))} | healthy={t.get('healthy','?')} | fault={t.get('fault','?')}")
        if self.settings_save_pending and now-self.save_requested>5:
            self.settings_save_pending=False;self.save_after_apply=False
            self.settings_result='Save timed out; not confirmed. Retry Save to robot while disarmed.'
            self.note(self.settings_result)
        if self.settings_save_pending:
            status='Saving to robot...'
        elif not connected or stale:
            status='Save state unavailable while disconnected/stale. '+self.settings_result
        elif t.get('settings_saved') is True:
            status=f"Active settings SAVED on ESP32 (read back). Loaded from: {t.get('settings_source','?')}."
        elif t.get('settings_saved') is False:
            status='Active settings TEMPORARY; use Save to robot before restart/upload. '+self.settings_result
        else:
            status=self.settings_result or 'This firmware does not report saved state; wait for a settings saved acknowledgement.'
        self.settings_status.set(status)
        self.service_travel(now)
        self.service_height(now)
        self.control.set(control_summary(t))
        self.live.set('IMU / commanded wheel outputs (no encoders):\n'+' | '.join(f'{k}: {t.get(k,"?")}' for k in ('error_deg','pitch_deg','target_deg','rate_dps','command_mps','command_rpm'))+'\n'+
                      ' | '.join(f'{k}: {t.get(k,"?")}' for k in ('read_us','control_us','max_read_us','max_control_us','max_sample_gap_us','command_accel','saturated','build','servo_duty_read','servo_hz_read','sensor_initialized','imu_address','health_count','not_ready','accel_xyz','gyro_xyz','dt_ms','age_ms','errors','late','enable_left','enable_right','left_step_hz','right_step_hz','steps_left','steps_right','firmware')))
        self.commission_state.set(f"testing={t.get('testing','?')} | PWM ready={t.get('servo_pwm_ready','?')} | Servo commands R/L: {t.get('right_servo_us','?')}/{t.get('left_servo_us','?')} us (no position feedback)")
        c=self.canvas;c.delete('all');w=max(c.winfo_width(),10);h=max(c.winfo_height(),10)
        c.create_line(0,h/2,w,h/2,fill='#667788')
        for index,color in ((1,'#55baff'),(2,'#ffad55'),(3,'#77dd99')):
            points=[]
            for sample in self.history:
                x=w*(1-(now-sample[0])/40);y=h/2-sample[index]*h/60
                if x>=0:points.extend((x,y))
            if len(points)>=4:c.create_line(*points,fill=color,width=2)
        self.root.after(50,self.tick)

    def close(self):
        self.disconnect()
        if self.log:self.log.close()
        self.root.after(200,self.root.destroy)

if __name__=='__main__':
    root=tk.Tk();Dashboard(root);root.mainloop()

