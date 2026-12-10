"""BIPED1 parsing and diagnostic orientation; no hardware access at import."""
import math
from dataclasses import dataclass

NAMES = ('Left thigh / D2', 'Left knee / D3', 'Right thigh / D4', 'Right knee / D5')

def defaults():
    return [dict(center=1500, direction=1, amplitude=0, low=1400, high=1600,
                 measured=False) for _ in NAMES]

def config_commands(rows):
    if len(rows) != 4:
        raise ValueError('Exactly four joints required')
    commands=[]
    for j,r in enumerate(rows):
        c,d,a,lo,hi=[int(r[k]) for k in ('center','direction','amplitude','low','high')]
        if not (1000<=lo<c<hi<=2000 and d in (-1,1) and 0<=a<=150
                and lo<=c-a and c+a<=hi):
            raise ValueError(f'{NAMES[j]}: check limits, center, direction, amplitude')
        commands.append(f'CONFIG {j} {c} {d} {a} {lo} {hi} {int(bool(r["measured"]))}')
    return commands

def parse(line):
    f=line.strip().split(',')
    try:
        if f[0]=='IMU1' and len(f)==8:
            stamp=int(f[1]);v=tuple(float(x) for x in f[2:])
            if not 0<=stamp<2**32 or not all(math.isfinite(x) for x in v): return None
            if any(abs(x)>16 for x in v[:3]) or any(abs(x)>2500 for x in v[3:]): return None
            return ('imu', stamp, v)
        if f[0]=='CTRL1' and len(f)==13:
            stamp=int(f[1]);phase=float(f[3]);mask=int(f[4]);p=tuple(int(x) for x in f[5:])
            if not 0<=stamp<2**32:return None
            if f[2] not in ('OFF','ARMED','JOG','STEP','FAULT') or not math.isfinite(phase):return None
            if not 0<=phase<=1 or not 0<=mask<=15 or any(not 1000<=x<=2000 for x in p):return None
            return ('ctrl',stamp,f[2],phase,mask,p)
    except (ValueError,IndexError):pass
    return None

def mul(a,b):
    w,x,y,z=a; W,X,Y,Z=b
    return (w*W-x*X-y*Y-z*Z,w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W)

def angles(q):
    w,x,y,z=q
    return tuple(math.degrees(v) for v in
        (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
         math.asin(max(-1,min(1,2*(w*y-z*x)))),
         math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))))

@dataclass
class Orientation:
    q: tuple=(1.,0.,0.,0.)
    reference: tuple=(1.,0.,0.,0.)
    bias: tuple=(0.,0.,0.)
    stamp: object=None
    dt: float=0.
    gaps: int=0

    def update(self,stamp,v):
        ax,ay,az=v[:3];norm=math.sqrt(ax*ax+ay*ay+az*az)
        if self.stamp is None:
            if .85<norm<1.15:
                r=math.atan2(ay,az);p=math.atan2(-ax,math.hypot(ay,az))
                self.q=mul((math.cos(p/2),0,math.sin(p/2),0),(math.cos(r/2),math.sin(r/2),0,0))
            self.stamp=stamp;return
        dt=((stamp-self.stamp)&0xffffffff)/1e6;self.stamp=stamp;self.dt=dt
        if not 0<dt<=.1:self.gaps+=1;return
        gyro=[math.radians(g-b) for g,b in zip(v[3:],self.bias)]
        if .85<norm<1.15:
            w,x,y,z=self.q
            expected=(2*(x*z-w*y),2*(w*x+y*z),1-2*(x*x+y*y))
            a=(ax/norm,ay/norm,az/norm);e=expected
            error=(a[1]*e[2]-a[2]*e[1],a[2]*e[0]-a[0]*e[2],a[0]*e[1]-a[1]*e[0])
            gyro=[g+2*err for g,err in zip(gyro,error)]
        dq=mul(self.q,(0,*gyro));q=tuple(a+.5*dt*b for a,b in zip(self.q,dq))
        length=math.sqrt(sum(x*x for x in q));self.q=tuple(x/length for x in q)

    def displayed(self):
        w,x,y,z=self.reference
        return angles(mul((w,-x,-y,-z),self.q))

def stationary_bias(samples):
    """Three seconds of sequential (unwrapped seconds, six-value sample)."""
    if len(samples)<250 or not 2.5<=samples[-1][0]-samples[0][0]<=4:
        raise ValueError('Need roughly 3 seconds of fresh 100Hz samples')
    if any(not 0<samples[i][0]-samples[i-1][0]<.05 for i in range(1,len(samples))):
        raise ValueError('Timing gaps during calibration')
    values=[v for _,v in samples]
    norms=[math.sqrt(sum(x*x for x in v[:3])) for v in values]
    if not .9<sum(norms)/len(norms)<1.1 or max(norms)-min(norms)>.05:
        raise ValueError('Keep sensor stationary: acceleration changed')
    if max(abs(x) for v in values for x in v[3:])>5:
        raise ValueError('Keep sensor stationary: gyro motion detected')
    for k in range(3):
        if max(v[k] for v in values)-min(v[k] for v in values)>.05:
            raise ValueError('Keep sensor stationary: axis motion detected')
    return tuple(sum(v[k] for v in values)/len(values) for k in range(3,6))
