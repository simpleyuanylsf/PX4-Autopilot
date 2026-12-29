"""Experiment 6. Offline pitch replay for delay_trial.py logs, 250 Hz."""
from pathlib import Path
import argparse, json
import numpy as np
from scipy.signal import butter,lfilter
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser()
p.add_argument('run',nargs='?',default='delay01')
p.add_argument('--auto',action='store_true')
args=p.parse_args()
root=Path.home()/'px4-indi-runs'
src=root/args.run
out=src/'filter_sync'
out.mkdir(exist_ok=True)
def pause(msg):
    if not args.auto: input(msg+'，回车继续 > ')
dt=.004
def lp(x,fc):
    a=dt/(dt+1/(2*np.pi*fc))
    return lfilter([a],[1,a-1],x)
def gyro(x):return lfilter(*butter(2,40,fs=250),x)
def lag(x,n):return np.r_[np.zeros(n),x[:len(x)-n]]
def paths(m):
    # m[k] describes the motor state at timestamp k. Test 0/1/2 additional ticks.
    f=lp(lp(gyro(m),20),8)
    return [lp(m,8),lp(lp(m,20),8),f,lag(f,1),lag(f,2)]
names=['Original','Add 20 Hz','40+20 Hz','40+20 Hz +4 ms','40+20 Hz +8 ms']
pause('第一步，模拟 8 Hz 电机有效输入，单独观察传感器滤波')
t=np.arange(1000)*dt
x=np.sin(2*np.pi*8*t)
# Right-endpoint integration and backward difference cancel; no extra sample delay here.
q=np.cumsum(x)*dt
ref=lp(lp(np.diff(gyro(q),prepend=0)/dt,20),8)
wave=paths(x)
def phase(a):return np.dot(a[500:],np.exp(-2j*np.pi*8*t[500:]))
for name,w in zip(names,wave):
    print(name,'相对反馈超前 ms',round(np.angle(phase(w)/phase(ref))*1000/(2*np.pi*8),3))
pause('第二步，回放 PX4 飞行，比较原始和匹配路径')
ms,cmd,rot,raw,q,acc=np.loadtxt(src/'aligned.csv',delimiter=',',skiprows=1).T
assert np.allclose(np.diff(ms),4)
ev={a['event']:a['position']['time_boot_ms'] for a in json.loads((src/'events.json').read_text())}
edges=np.array([ev[k]-ev['on0'] for k in ev if k.startswith(('on','off'))])
assert len(edges)==12
# Convert differential rotor speed command back to normalized pitch.
u=cmd*np.sqrt(2)/850
alpha=dt/(.020+dt)
motor=lfilter([alpha],[1,alpha-1],lag(u,1))
pred=np.array(paths(motor))*229.36
meas=lp(acc,8)
# Independent sensor reconstruction cross-check.
replay=lp(np.diff(gyro(raw),prepend=0)/dt,20)
print('重放 PX4 角加速度 RMSE',np.std((acc-replay)[ms>0]))
res=meas-pred
# Unknown external torque = nuisance constant per plateau. Exclude switching and settling.
segments=[(ms>a+140)&(ms<b-80) for a,b in zip(edges,edges[1:])]
def rms(ys):return np.sqrt(np.mean(ys**2,axis=1))
def score(parts):return rms(np.hstack([res[:,k]-res[:,k].mean(1,keepdims=True) for k in parts]))
scores=np.stack([score(segments),score(segments[::2]),score(segments[1::2])],1)
pause('第三步，用四个转子的实测速度替换 20 ms 电机估计')
samples=np.loadtxt(src/'rotor.csv',delimiter=',')
idx=np.searchsorted(samples[:,0],(ms+ev['on0'])*1000)
assert np.allclose(samples[idx,0],(ms+ev['on0'])*1000,rtol=0,atol=1)
actual=(samples[idx,1:]**2)@np.array([1,-1,1,-1])/(4*2*769.17*850/np.sqrt(2))
res=meas-229.36*np.array(paths(actual))
check=score(segments)
print('实测转速对照，各方案残差',np.round(check,5))
for name,row in zip(names,scores):print(name,'去均值残差 RMS (全部/施扰/撤除后)',np.round(row,5))
with (out/'scores.csv').open('w') as f:
    print('path,model_all,model_on,model_off,rotor_all',file=f)
    for n,row,v in zip(names,scores,check):print(n,*row,v,sep=',',file=f)
np.savetxt(out/'replay.csv',np.c_[ms,meas,pred.T],delimiter=',',header='ms,measured,'+','.join(names),comments='')
fig,axs=plt.subplots(3,1,figsize=(11,9),layout='constrained')
a,b,c=axs
k=t>=3.75
for y,label,style in [(ref,'Sensor path','-'),(wave[0],'Original','--'),(wave[2],'Matched',':')]:
    a.plot((t[k]-3.75)*1000,y[k],style,label=label,lw=2)
a.set(title='8 Hz test | identical input, no transport delay',ylabel='Normalized amplitude',xlabel='Time (ms)')
k=(ms>edges[1]-80)&(ms<edges[1]+480)
for y,label in [(meas,'Acceleration feedback'),(pred[0],names[0]),(pred[2],names[2])]:
    b.plot(ms[k]-edges[1],y[k],label=label)
b.axvspan(-80,140,alpha=.1,color='gray')
b.set(title='Flight replay | first torque release, shaded samples excluded',ylabel='Pitch acceleration (rad/s²)',xlabel='Time from approximate release (ms)')
for j,(label,vals) in enumerate([('Motor model',scores[:,0]),('Measured rotor speed',check)]):
    c.bar(np.arange(5)+(j-.5)*.34,vals,.34,label=label)
c.set_xticks(np.arange(5),names)
c.set(ylabel='Residual RMS (rad/s²)',title='Plateau residual after subtracting each interval mean')
for ax in axs:ax.legend(ncol=3,fontsize=8);ax.grid(alpha=.15)
fig.savefig(out/'sync.png',dpi=145)
print(out)
