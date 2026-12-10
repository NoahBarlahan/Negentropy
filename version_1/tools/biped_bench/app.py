"""Local bench dashboard. R4 owns actuator timing/watchdog; GUI is diagnostics."""
import json
import math
import queue
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
import serial
from serial.tools import list_ports
from core import NAMES, defaults, config_commands, parse, Orientation, stationary_bias, mul

ROOT=Path(__file__).resolve().parents[2]
DATA=ROOT/'data'/'biped_bench'

class Link:
    def __init__(self,port,config):
        self.events=queue.Queue(2000);self.commands=queue.Queue(100)
        self.annotations=queue.Queue(100)
        self.stop=threading.Event();self.ui_alive=time.monotonic();self.dropped=0
        DATA.mkdir(parents=True,exist_ok=True)
        self.path=DATA/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.jsonl')
        self.config=config;self.port=port
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def send(self,line):self.commands.put_nowait(line)
    def emit(self,line):
        try:self.events.put_nowait((time.monotonic(),line))
        except queue.Full:self.dropped+=1
    def run(self):
        try:
            with self.path.open('w',encoding='utf-8') as log, serial.Serial(self.port,115200,timeout=.02,write_timeout=.2) as conn:
                def record(kind,line):
                    log.write(json.dumps(dict(host_monotonic=time.monotonic(),kind=kind,value=line))+'\n')
                record('config_snapshot',self.config);buf=bytearray();last_ping=0
                def write(line):conn.write((line+'\n').encode('ascii'));record('tx',line)
                write('STOP');write('HELLO')
                while not self.stop.is_set():
                    now=time.monotonic()
                    if now-self.ui_alive<.4 and now-last_ping>.2:write('PING');last_ping=now
                    for _ in range(10):
                        try:line=self.commands.get_nowait()
                        except queue.Empty:break
                        write(line)
                    for _ in range(20):
                        try:event=self.annotations.get_nowait()
                        except queue.Empty:break
                        record('host_event',event)
                    for byte in conn.read(min(conn.in_waiting or 1,2048)):
                        if byte==10:
                            line=buf.decode(errors='replace').strip();buf.clear()
                            record('rx',line);self.emit(line)
                        elif len(buf)<512:buf.append(byte)
                        else:buf.clear();self.emit('ERR oversized serial line')
                    log.flush()
                write('STOP')
        except Exception as exc:self.emit('LINK_ERROR '+str(exc))
        finally:self.emit('LINK_CLOSED')

class App:
    def __init__(self,root):
        self.root=root;self.link=None;self.fusion=Orientation();self.samples=deque(maxlen=300)
        self.history=deque(maxlen=400);self.latest_ctrl=None;self.last_imu=0;self.last_ctrl=0
        self.device_elapsed=0.;self.last_stamp=None;self.mode='OFF';self.rows=defaults()
        self.acknowledged={}
        root.title('Negentropy — supported bench');root.geometry('1200x900')
        top=ttk.Frame(root);top.pack(fill='x')
        self.port=tk.StringVar();self.ports=ttk.Combobox(top,textvariable=self.port,width=16);self.ports.pack(side='left')
        ttk.Button(top,text='Refresh ports',command=self.refresh).pack(side='left');self.refresh()
        ttk.Button(top,text='Connect (no motion)',command=self.connect).pack(side='left')
        ttk.Button(top,text='Disconnect',command=self.disconnect).pack(side='left')
        tk.Button(top,text='STOP / RELEASE',bg='#c62828',fg='white',command=self.stop).pack(side='right')
        ttk.Label(root,text='SUPPORTED EXPERIMENT • No balance correction • STOP releases torque; use a physical power switch',foreground='#a02020').pack()
        self.status=tk.StringVar(value='Disconnected');ttk.Label(root,textvariable=self.status).pack()
        self.readout=tk.StringVar();ttk.Label(root,textvariable=self.readout,font=('Consolas',11)).pack()
        self.canvas=tk.Canvas(root,height=240,bg='#101820');self.canvas.pack(fill='x')
        controls=ttk.Frame(root);controls.pack(fill='x')
        ttk.Button(controls,text='Calibrate stationary gyro (last 3s)',command=self.calibrate).pack(side='left')
        ttk.Button(controls,text='Zero displayed orientation',command=self.zero).pack(side='left')
        ttk.Label(controls,text='Long edge = sensor Y; yaw is relative and drifts').pack(side='left')
        panel=ttk.LabelFrame(root,text='Calibration in microseconds — defaults are UNMEASURED; direction + = hip forward / knee flexion')
        panel.pack(fill='x');self.fields=[]
        for col,label in enumerate(('Joint','Reference','Direction ±1','Amplitude','Min','Max','Measured & direction checked')):
            ttk.Label(panel,text=label).grid(row=0,column=col)
        for j,name in enumerate(NAMES):
            ttk.Label(panel,text=name).grid(row=j+1,column=0,sticky='w');variables={}
            for col,key in enumerate(('center','direction','amplitude','low','high'),1):
                var=tk.StringVar(value=str(self.rows[j][key]));variables[key]=var
                ttk.Entry(panel,textvariable=var,width=10).grid(row=j+1,column=col)
            variables['measured']=tk.BooleanVar(value=False)
            ttk.Checkbutton(panel,variable=variables['measured']).grid(row=j+1,column=6);self.fields.append(variables)
        bar=ttk.Frame(root);bar.pack(fill='x')
        ttk.Button(bar,text='Save settings',command=self.save).pack(side='left')
        ttk.Button(bar,text='Load settings (no send)',command=self.load).pack(side='left')
        ttk.Button(bar,text='Send configuration (OFF only)',command=self.configure).pack(side='left')
        self.power=tk.BooleanVar();ttk.Checkbutton(root,text='I changed servo power to a suitable EXTERNAL supply, common GND; robot supported; IMU axes confirmed',variable=self.power).pack(anchor='w')
        motors=ttk.Frame(root);motors.pack(fill='x')
        ttk.Button(motors,text='ARM (still no pulses)',command=self.arm).pack(side='left')
        self.joint=tk.StringVar(value=NAMES[0]);ttk.Combobox(motors,textvariable=self.joint,values=NAMES,state='readonly',width=21).pack(side='left')
        self.pulse=tk.StringVar(value='1500');ttk.Entry(motors,textvariable=self.pulse,width=7).pack(side='left')
        ttk.Button(motors,text='JOG selected to pulse',command=self.jog).pack(side='left')
        self.period=tk.StringVar(value='4000');ttk.Entry(motors,textvariable=self.period,width=7).pack(side='left')
        ttk.Button(motors,text='Start supported STEP (ms/cycle)',command=self.step).pack(side='left')
        self.pulses=tk.StringVar(value='No controller telemetry');ttk.Label(root,textvariable=self.pulses,font=('Consolas',10)).pack()
        ttk.Label(root,text='Graphs: raw acceleration (±2g) | raw angular velocity (±100°/s) | target − sent pulse (±100µs). Clipped graph only; logs retain values.').pack()
        self.graph=tk.Canvas(root,height=125,bg='#101820');self.graph.pack(fill='x')
        self.events=tk.Text(root,height=7,state='disabled');self.events.pack(fill='both',expand=True)
        root.protocol('WM_DELETE_WINDOW',self.close);root.bind('<Escape>',lambda e:self.stop())
        self.tick()
    def note(self,line):
        self.events.configure(state='normal');self.events.insert('end',line+'\n')
        if int(self.events.index('end-1c').split('.')[0])>150:self.events.delete('1.0','30.0')
        self.events.see('end');self.events.configure(state='disabled')
    def refresh(self):self.ports['values']=[p.device for p in list_ports.comports()]
    def settings(self):
        rows=[{k:(v.get() if k=='measured' else int(v.get())) for k,v in row.items()} for row in self.fields]
        config_commands(rows);return rows
    def action(self,fn):
        try:fn()
        except Exception as exc:messagebox.showerror('Bench',str(exc))
    def send(self,line):
        if self.link is None or not self.link.thread.is_alive():raise ValueError('Connect first')
        self.link.send(line);self.note('TX '+line)
    def connect(self):
        def run():
            if self.link is not None:raise ValueError('Disconnect previous connection first')
            if not self.port.get():raise ValueError('Choose the R4 COM port')
            self.fusion=Orientation();self.samples.clear();self.history.clear()
            self.last_stamp=None;self.device_elapsed=0;self.last_imu=self.last_ctrl=0;self.latest_ctrl=None
            self.power.set(False);self.mode='OFF';self.link=Link(self.port.get(),self.settings())
            self.acknowledged.clear()
            self.note('LOG '+str(self.link.path))
        self.action(run)
    def disconnect(self):
        if self.link:
            self.link.stop.set();self.link.thread.join(timeout=.5)
            if self.link.thread.is_alive():self.note('Waiting for serial thread; watchdog will release outputs');return
            self.link=None
        self.power.set(False);self.mode='OFF';self.last_imu=self.last_ctrl=0
    def stop(self):
        self.power.set(False)
        if self.link:self.action(lambda:self.send('STOP'))
    def configure(self):
        def run():
            if self.mode!='OFF':raise ValueError('STOP first, then wait for OFF telemetry')
            for command in config_commands(self.settings()):self.send(command)
        self.action(run)
    def arm(self):
        def run():
            if not self.power.get():raise ValueError('External servo supply and support are required')
            if time.monotonic()-self.last_imu>.2 or time.monotonic()-self.last_ctrl>.3:raise ValueError('Fresh sensor and controller telemetry required')
            self.send('POWER EXTERNAL');self.send('MOUNT CONFIRMED');self.send('ARM')
        self.action(run)
    def jog(self):
        def run():
            j=NAMES.index(self.joint.get());pulse=int(self.pulse.get())
            if self.mode not in ('ARMED','JOG'):raise ValueError('ARM first')
            if self.acknowledged.get(j)!=config_commands(self.settings())[j]:raise ValueError('Send configuration and wait for OK acknowledgments first')
            self.send(f'JOG {j} {pulse}')
        self.action(run)
    def step(self):
        def run():
            if self.mode!='ARMED':raise ValueError('STOP then ARM before stepping')
            rows=self.settings();period=int(self.period.get())
            if not all(r['measured'] and r['amplitude']>0 for r in rows):raise ValueError('Measure all references/directions; set small nonzero amplitudes and send configuration first')
            if not 2000<=period<=10000:raise ValueError('Cycle must be 2000–10000ms')
            if any(self.acknowledged.get(j)!=c for j,c in enumerate(config_commands(rows))):raise ValueError('Send configuration and wait for all OK acknowledgments first')
            self.send(f'STEP {period}')
        self.action(run)
    def save(self):
        def run():
            DATA.mkdir(parents=True,exist_ok=True);path=DATA/'settings.json'
            path.write_text(json.dumps(dict(version=1,joints=self.settings(),cycle_ms=int(self.period.get())),indent=2))
            self.note('SAVED '+str(path))
        self.action(run)
    def load(self):
        def run():
            obj=json.loads((DATA/'settings.json').read_text());config_commands(obj['joints'])
            if obj['version']!=1:raise ValueError('Unsupported settings version')
            for row,values in zip(self.fields,obj['joints']):
                for k,var in row.items():var.set(values[k])
            self.period.set(str(obj['cycle_ms']));self.note('Loaded locally; send configuration explicitly while OFF')
        self.action(run)
    def calibrate(self):
        def run():
            if self.mode!='OFF' or time.monotonic()-self.last_imu>.2:raise ValueError('STOP, keep still and collect 3 seconds of fresh data')
            self.fusion.bias=stationary_bias(list(self.samples));self.note('HOST gyro bias dps '+str(self.fusion.bias))
            self.link.annotations.put_nowait(dict(gyro_bias_dps=self.fusion.bias))
            self.note('Calibration affects display fusion only; firmware tilt trip uses raw acceleration')
        self.action(run)
    def zero(self):
        if time.monotonic()-self.last_imu>.2:return
        self.fusion.reference=self.fusion.q
        if self.link:self.link.annotations.put_nowait(dict(display_reference=self.fusion.reference))
    def tick(self):
        now=time.monotonic()
        if self.link:
            self.link.ui_alive=now
            for _ in range(500):
                try:arrival,line=self.link.events.get_nowait()
                except queue.Empty:break
                row=parse(line)
                if row and row[0]=='imu':
                    _,stamp,v=row
                    if self.last_stamp is not None:
                        delta=((stamp-self.last_stamp)&0xffffffff)/1e6
                        if delta>.1:self.samples.clear()
                        self.device_elapsed+=delta
                    self.last_stamp=stamp;self.fusion.update(stamp,v)
                    self.samples.append((self.device_elapsed,v));self.last_imu=arrival
                    errors=(0,0,0,0) if not self.latest_ctrl else tuple(a-b for a,b in zip(self.latest_ctrl[5][:4],self.latest_ctrl[5][4:]))
                    self.history.append((v,errors));self.last_v=v
                elif row and row[0]=='ctrl':
                    self.latest_ctrl=row;self.mode=row[2];self.last_ctrl=arrival
                    self.pulses.set(f'{row[2]} phase={row[3]:.3f} attached mask={row[4]:04b}  target={row[5][:4]}  sent={row[5][4:]} µs (NO measured joint angles)')
                elif line:
                    self.note(line)
                    if line.startswith('OK CONFIG '):
                        try:self.acknowledged[int(line.split()[2])]=line[3:]
                        except (ValueError,IndexError):pass
                    if line.startswith('BIPED1 supported'):
                        self.acknowledged.clear();self.fusion=Orientation();self.samples.clear()
                        self.last_stamp=None;self.device_elapsed=0
                    if line.startswith(('FAULT','LINK_','BIPED1 supported')):self.power.set(False)
        fresh=now-self.last_imu<.3;ctrl_fresh=now-self.last_ctrl<.3
        self.status.set(f'{"LIVE" if fresh else "STALE / DISCONNECTED"} | controller {self.mode if ctrl_fresh else "STALE"} | sample dt {self.fusion.dt*1000:.1f} ms | gaps {self.fusion.gaps} | UI queue drops {self.link.dropped if self.link else 0}')
        if fresh:
            v=self.last_v;ang=self.fusion.displayed();norm=math.sqrt(sum(x*x for x in v[:3]))
            self.readout.set(f'a[g] {v[0]:+.3f} {v[1]:+.3f} {v[2]:+.3f} | |a| {norm:.3f} | gyro[dps] {v[3]:+.2f} {v[4]:+.2f} {v[5]:+.2f}\nDisplay XYZ Euler [deg] {ang[0]:+.1f} {ang[1]:+.1f} {ang[2]:+.1f} | host bias {tuple(round(x,3) for x in self.fusion.bias)}')
        else:self.readout.set('Sensor values stale — no fresh orientation claim')
        self.draw(fresh);self.root.after(100,self.tick)
    def draw(self,fresh):
        c=self.canvas;c.delete('all');w=max(c.winfo_width(),400);h=240
        q=self.fusion.q;rw,rx,ry,rz=self.fusion.reference;q=mul((rw,-rx,-ry,-rz),q)
        def project(v):
            x,y,z=mul(mul(q,(0,*v)),(q[0],-q[1],-q[2],-q[3]))[1:]
            return (w/2+70*(x+.5*y),h/2+40*y-65*z)
        vertices=[project((x,y,z)) for x in (-.6,.6) for y in (-1.4,1.4) for z in (-.2,.2)]
        for i in range(8):
            for bit in (1,2,4):
                j=i^bit
                if i<j:c.create_line(*vertices[i],*vertices[j],fill='#55ccee' if fresh else '#666',width=2)
        for axis,col,label in (((1,0,0),'#ff6666','X right'),((0,1,0),'#66ff88','Y forward'),((0,0,1),'#66aaff','Z up')):
            end=project(tuple(1.8*v for v in axis));c.create_line(*project((0,0,0)),*end,fill=col,arrow='last');c.create_text(*end,text=label,fill=col)
        c.create_text(12,12,anchor='nw',text='DIAGNOSTIC ORIENTATION' if fresh else 'STALE ORIENTATION',fill='white')
        g=self.graph;g.delete('all');width=max(g.winfo_width(),400);colors=('#ff6666','#66ff88','#66aaff','#ffcc55')
        hist=list(self.history)
        for panel,scale in enumerate((2,100,100)):
            left=panel*width/3;pw=width/3;g.create_line(left,62,left+pw,62,fill='#555')
            for k in range(4 if panel==2 else 3):
                pts=[]
                for i,(v,e) in enumerate(hist):
                    val=(v[k] if panel==0 else v[k+3] if panel==1 else e[k])/scale
                    pts.extend((left+i*pw/400,62-max(-1,min(1,val))*55))
                if len(pts)>=4:g.create_line(*pts,fill=colors[k])
    def close(self):
        self.disconnect();self.root.destroy()

if __name__=='__main__':
    root=tk.Tk();App(root);root.mainloop()
