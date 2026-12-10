"""Serial bench protocol; importing this module never opens a port."""
import csv,io,math,time

COLUMNS=['t_ms','ax_g','ay_g','az_g','gx_dps','gy_dps','gz_dps','pitch_deg','roll_deg']

def parse_imu(line):
    fields=line.strip().split(',')
    if len(fields)!=10 or fields[0]!='IMU': return None
    try: values=[float(v) for v in fields[1:]]
    except ValueError: return None
    if not all(math.isfinite(v) for v in values): return None
    return dict(zip(COLUMNS,values))

def capture(port,seconds=5,on_line=None):
    import serial
    if not 1<=seconds<=60: raise ValueError('Capture duration must be 1–60 seconds.')
    rows=[];messages=[]
    with serial.Serial(port,115200,timeout=.15,write_timeout=1) as link:
        # Opening USB serial can reset an ESP32; firmware boots with PWM off.
        time.sleep(2);link.reset_input_buffer();link.write(b'IMU_START\n')
        try:
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                line=link.readline().decode(errors='replace').strip()
                row=parse_imu(line)
                if row:
                    rows.append(row)
                    if on_line is not None: on_line(line)
                elif line: messages.append(line)
        finally: link.write(b'IMU_STOP\nSTOP\n')
    if not rows: raise ValueError('No valid BMI270 samples. '+ ' '.join(messages[-4:]))
    out=io.StringIO();writer=csv.DictWriter(out,fieldnames=COLUMNS);writer.writeheader();writer.writerows(rows)
    return rows,out.getvalue(),messages

def stationary_summary(rows):
    if len(rows)<20: return {'samples':len(rows),'stationary_check':'INSUFFICIENT DATA'}
    norms=[math.sqrt(sum(r[k]**2 for k in ('ax_g','ay_g','az_g'))) for r in rows]
    gravity=sum(norms)/len(norms)
    gyro=max(sum(abs(r[k]) for r in rows)/len(rows) for k in ('gx_dps','gy_dps','gz_dps'))
    passed=.7<=gravity<=1.3 and gyro<15
    return {'samples':len(rows),'mean_accel_magnitude_g':gravity,'max_mean_abs_gyro_dps':gyro,
            'stationary_check':'PLAUSIBLE' if passed else 'CHECK ORIENTATION / MOTION / WIRING',
            'scope':'Heuristic stationary sanity check, not a sensor self-test or calibration.'}
