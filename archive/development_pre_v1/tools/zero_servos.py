"""Interactive, one-servo-at-a-time pulse calibration. No connection on import."""
import sys,time,threading
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from robot_store import load,save,revision,NAMES

def main():
    import serial
    from serial.tools import list_ports
    print('Upload firmware/servo_zero_uno_r4/servo_zero_uno_r4.ino for Uno R4 Minima. Support robot / disconnect linkages.')
    print('Only one servo is enabled at a time. Initial movement can jump. STOP releases holding torque.')
    print('Ports:',', '.join(p.device for p in list_ports.comports()) or '(none)')
    port=input('Controller COM port: ').strip()
    cfg=load();rev=revision(cfg);last=None;accepted=None;lock=threading.Lock();done=threading.Event()
    with serial.Serial(port,115200,timeout=.15,write_timeout=1) as link:
        time.sleep(2);link.reset_input_buffer()
        def write(text):
            with lock: link.write((text+'\n').encode())
        def worker():
            nonlocal accepted
            while not done.is_set():
                try:
                    write('PING')
                    end=time.monotonic()+.8
                    while time.monotonic()<end and not done.is_set():
                        line=link.readline().decode(errors='replace').strip()
                        if line:
                            print('\nBoard:',line)
                            parts=line.split()
                            if len(parts)==4 and parts[:2]==['OK','ZERO']:
                                try: accepted=(NAMES[int(parts[2])],int(parts[3]))
                                except (ValueError,IndexError): pass
                except Exception as exc:
                    print('Serial stopped:',exc);done.set()
        write('WATCHDOG ON')
        thread=threading.Thread(target=worker,daemon=True);thread.start()
        print('Indices:',dict(enumerate(NAMES)))
        print('Enter e.g. 0 1500 to test pulse; SAVE stores last acknowledged zero; STOP; QUIT.')
        try:
            while not done.is_set():
                s=input('zero> ').strip()
                if s.upper()=='QUIT': break
                if s.upper()=='STOP': write('STOP');last=None;accepted=None;continue
                if s.upper()=='SAVE':
                    if last is None or accepted!=last: print('Wait for matching OK ZERO acknowledgement before saving.');continue
                    # Saving records the user's intended zero; confirm physical position yourself.
                    name,us=last
                    cfg['servos'][name]['zero_us']=us
                    rec=save(cfg,'Manual servo-zero reference; verify mechanical zero.',expected=rev)
                    rev=rec['revision'];print('Saved',name,us,'us; calibration flag remains unconfirmed.');continue
                try:
                    index,us=map(int,s.split());name=NAMES[index] if 0<=index<4 else None
                    if name is None: raise ValueError('Index must be 0..3.')
                    limits=cfg['servos'][name]
                    if not limits['min_us']<=us<=limits['max_us']: raise ValueError('Outside saved pulse limits.')
                    accepted=None;write(f'ZERO {index} {us}');last=(name,us)
                except (ValueError,IndexError) as exc: print('Not sent:',exc)
        finally:
            done.set();thread.join(timeout=2);write('STOP')

if __name__=='__main__':
    try: main()
    except (KeyboardInterrupt,EOFError): print('\nCalibration stopped.')
    except Exception as exc: print('Calibration error:',exc);sys.exit(1)
