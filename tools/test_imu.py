"""Stationary BMI270 capture, printing, logging and heuristic sanity check."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from bench_link import capture,stationary_summary
from robot_store import load,record_run

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--port');parser.add_argument('--seconds',type=int,default=10)
    args=parser.parse_args();port=args.port or input('ESP32 COM port: ').strip()
    print('Keep sensor still. Upload bench_tools firmware and confirm pins first. PWM is disabled for this test.')
    rows,text,messages=capture(port,args.seconds,on_line=print)
    for line in messages: print(line)
    summary=stationary_summary(rows)
    run=record_run(text,load(),summary)
    print(json.dumps(summary,indent=2));print('Saved trial:',run)
    if summary['stationary_check']!='PLAUSIBLE': return 1
    print('Next: tilt each axis, rotate each axis, and verify responsive readings. This is not factory self-test.')
    return 0

if __name__=='__main__':
    try: sys.exit(main())
    except Exception as exc: print('IMU test failed:',exc);sys.exit(1)
