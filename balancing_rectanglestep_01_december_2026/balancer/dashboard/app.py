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
                      restore_command, encode, may_arm)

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
                    buffer += device.read(2048)
                    while b'\n' in buffer:
                        frame, buffer = buffer.split(b'\n',1)
                        try:
                            item=json.loads(frame)
                            if isinstance(item,dict): self.emit(item)
                        except (ValueError,UnicodeError): pass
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
        self.populate=True
        root.title('Rectanglestep — USB balancing bench')
        root.geometry('1060x850')
        top=ttk.Frame(root);top.pack(fill='x',padx=10,pady=6)
        self.port=tk.StringVar()
        self.ports=ttk.Combobox(top,textvariable=self.port,width=25);self.ports.pack(side='left')
        for label,fn in [('Refresh',self.refresh),('Connect',self.connect),('Disconnect',self.disconnect)]:
            ttk.Button(top,text=label,command=fn).pack(side='left',padx=3)
        tk.Button(top,text='STOP / DISARM',bg='#b00020',fg='white',command=lambda:self.action('stop')).pack(side='right')
        self.state=tk.StringVar(value='Disconnected — motor 12V OFF for calibration')
        ttk.Label(root,textvariable=self.state,wraplength=1020).pack(fill='x',padx=10)
        self.live=tk.StringVar();ttk.Label(root,textvariable=self.live,font=('Consolas',11)).pack(fill='x',padx=10,pady=5)
        row=ttk.Frame(root);row.pack(fill='x',padx=10)
        for label,fn in [('Arm',self.arm),('Calibrate',lambda:self.confirm('Hold intended upright pose STILL. Start calibration?', 'calibrate')),
                         ('Save calibration',lambda:self.action('save_cal')),('Cancel',lambda:self.action('cancel')),
                         ('Export calibration',lambda:self.action('export')),('Restore file',self.restore),
                         ('Clear calibration',lambda:self.confirm('Delete calibration from ESP32 flash?', 'clear_cal'))]:
            ttk.Button(row,text=label,command=fn).pack(side='left',padx=2)
        ttk.Label(root,text='Calibration: motor 12V OFF. Balance: physically support robot. Positive pitch = forward lean; no measured wheel speed.').pack(pady=5)
        panel=ttk.LabelFrame(root,text='Settings — changes require disarm; Apply = RAM, Save = apply then ESP32 NVS')
        panel.pack(fill='x',padx=10,pady=6)
        self.entries=[]
        for i,(name,unit,(lo,hi)) in enumerate(zip(FIELDS,UNITS,LIMITS)):
            col=(i%3)*3;r=i//3
            ttk.Label(panel,text=f'{name} ({unit})').grid(row=r,column=col,sticky='w',padx=5)
            entry=ttk.Entry(panel,width=10);entry.grid(row=r,column=col+1)
            ttk.Label(panel,text=f'{lo}…{hi}').grid(row=r,column=col+2,padx=6)
            self.entries.append(entry)
        ttk.Button(panel,text='Apply',command=lambda:self.apply(False)).grid(row=3,column=1,pady=5)
        ttk.Button(panel,text='Save',command=lambda:self.apply(True)).grid(row=3,column=4,pady=5)
        ttk.Button(panel,text='Toggle CSV log',command=self.logging).grid(row=3,column=7,pady=5)
        self.canvas=tk.Canvas(root,height=260,bg='#101b28');self.canvas.pack(fill='both',expand=True,padx=10)
        ttk.Label(root,text='Plot: blue = pitch error (deg), orange = commanded velocity ×20 (m/s). Last 40 seconds; scale ±30.').pack()
        self.events=tk.Text(root,height=7,state='disabled');self.events.pack(fill='x',padx=10,pady=6)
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
        self.received=0;self.telemetry={};self.populate=True;self.save_after_apply=False
        threading.Thread(target=self.link.worker,args=(self.port.get(),),daemon=True).start()

    def disconnect(self):
        if self.link:
            with self.link.lock:
                self.link.disconnect_requested=True;self.link.pending=None
        self.save_after_apply=False

    def action(self,cmd):
        try:
            if not self.link or not self.link.running:raise ValueError('Connect first')
            if cmd in ('stop','disarm'):self.save_after_apply=False
            self.link.send(cmd)
        except Exception as exc:messagebox.showerror('Command',str(exc))

    def confirm(self,text,command):
        if messagebox.askyesno('Confirm',text):self.action(command)

    def arm(self):
        if not may_arm(self.telemetry,time.monotonic()-self.received):
            messagebox.showerror('Arm','Need fresh, healthy, calibrated, disarmed balance firmware.');return
        self.confirm('Robot supported, wheel and correction polarity verified, area clear? Arm motors?', 'arm')

    def apply(self,save):
        try:
            cmd=settings_command([float(e.get()) for e in self.entries])
            self.save_after_apply=save;self.save_requested=time.monotonic()
            self.action(cmd)
        except ValueError as exc:messagebox.showerror('Settings',str(exc))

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
        self.writer.writerow(['utc','armed','pitch_deg','target_deg','rate_dps','command_mps','dt_ms','age_ms','errors','late'])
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
                    self.history.append((now,item['pitch_deg']-item['target_deg'],item['command_mps']*20))
                    if self.populate:
                        for e,v in zip(self.entries,item['settings']):e.delete(0,'end');e.insert(0,str(v))
                        self.populate=False
                    if self.log:
                        self.writer.writerow([datetime.now(timezone.utc).isoformat(),*[item[k] for k in ('armed','pitch_deg','target_deg','rate_dps','command_mps','dt_ms','age_ms','errors','late')]])
                elif kind=='event':
                    msg=item.get('message','');self.note(msg)
                    if self.save_after_apply:
                        self.save_after_apply=False
                        if msg=='settings applied (RAM)' and now-self.save_requested<2:self.action('save_settings')
                elif kind=='calibration':
                    try:
                        (ROOT/'calibration.json').write_text(json.dumps(calibration_file(item),indent=2)+'\n')
                        self.note('Saved calibration.json in repository')
                    except Exception as exc:self.note(f'Export failed: {exc}')
                elif kind=='closed':self.note('Disconnected; firmware heartbeat watchdog disarms');self.save_after_apply=False
        t=self.telemetry
        connected=self.link and self.link.running
        stale=now-self.received>.5
        self.state.set(f"{'CONNECTED' if connected else 'DISCONNECTED'} | {'STALE DATA' if stale else t.get('mode','')} | calibrated={t.get('calibrated','?')} | armed={('UNKNOWN' if stale else t.get('armed','?'))} | healthy={t.get('healthy','?')} | fault={t.get('fault','?')}")
        self.live.set(' | '.join(f'{k}: {t.get(k,"?")}' for k in ('pitch_deg','target_deg','rate_dps','command_mps','command_rpm','shadow_accel'))+'\n'+
                      ' | '.join(f'{k}: {t.get(k,"?")}' for k in ('dt_ms','age_ms','errors','late','enable_left','enable_right','step_hz','steps_left','steps_right','firmware')))
        c=self.canvas;c.delete('all');w=max(c.winfo_width(),10);h=max(c.winfo_height(),10)
        c.create_line(0,h/2,w,h/2,fill='#667788')
        for index,color in ((1,'#55baff'),(2,'#ffad55')):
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

