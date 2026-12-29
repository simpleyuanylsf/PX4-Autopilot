from pathlib import Path
import sys
from pyulog import ULog
import json,csv,numpy as np,subprocess
base=Path.home()/'px4-indi-runs/exp8'
rows=[]
manual='--manual' in sys.argv
dest=base/('manual' if manual else 'validation')
dest.mkdir(exist_ok=True)
for f in sorted(base.glob('*/pulse.json')):
    run=f.parent
    if (run/'SUCCESS').exists()==manual:continue
    logs=list(run.glob('log/*/*.ulg'))
    if len(logs)!=1:continue
    u=ULog(str(logs[0]))
    msgs=[m.message for m in u.logged_messages]
    if not any('Disarmed' in s for s in msgs):
        print('Waiting for disarm:',run.name);continue
    p=u.initial_parameters
    mode=['pid','original','matched'][int(p['MC_INDI_EN'])*(1+int(p['MC_INDI_SYNC']))]
    if not run.name.startswith(mode+'-') or any('PID fallback' in s for s in msgs) or (mode!='pid' and not any('active: '+mode in s for s in msgs)):
        print('Check mode',run.name);continue
    edges=np.array(json.loads(f.read_text()))
    if len(edges)!=4 or max(abs(edges[1::2]-edges[::2]-2))>.08:continue
    keys='MC_INDI_G_R MC_INDI_G_P MC_INDI_G_Y MC_INDI_K_RP MC_INDI_FILT MC_INDI_TAU IMU_GYRO_CUTOFF IMU_DGYRO_CUTOFF MIS_TAKEOFF_ALT'.split()
    if not np.allclose([p[k] for k in keys],[100,230,15,8,8,.02,40,20,3]):
        print('Different tuning, skipped',run.name);continue
    print(run.name,logs[0].name,edges,mode)
    def at(name,key):
        d=u.get_dataset(name).data
        ts=d['timestamp']*1e-6
        if t[0]<ts[0] or t[-1]>ts[-1]:raise ValueError('Insufficient log coverage')
        return np.interp(t,ts,d[key])
    def rms(x):return np.sqrt(np.mean(x*x))
    x=np.arange(-1000,1750)*.004
    for j,start in enumerate(edges[::2]):
        t=start+x
        dt=edges[2*j+1]-start
        q=at('vehicle_angular_velocity','xyz[1]')
        sp=at('vehicle_rates_setpoint','pitch')
        e=q-sp
        tor=at('vehicle_torque_setpoint','xyz[1]')
        xy=np.hypot(*[at('vehicle_local_position',k)-at('vehicle_local_position_setpoint',k) for k in 'xy'])
        mot=np.stack([at('actuator_motors',f'control[{k}]') for k in range(4)])
        def edge(a):
            k=(x>=a)&(x<a+.3)
            return rms(e[k])
        k=(x>=0)&(x<4)
        tail=(x>=dt)&(x<dt+2)
        v=np.abs(e[tail])
        hit=np.flatnonzero(np.convolve((v<.01).astype(int),np.ones(50),mode='valid')==50)
        values=dict(base=rms(e[x<-.1]),on=edge(0),off=edge(dt),hold=rms(e[(x>=.3)&(x<dt)]),rms4=rms(e[k]),peak=max(abs(e[k])),iae=.004*sum(abs(e[k])),torque=max(abs(tor[k])),xy=rms(xy[k]),motor=mot[:,k].max(),recover_ms=4*hit[0] if len(hit) else np.nan)
        rows.append(dict(mode=mode,run=run.name,pulse=j+1,**values))
        np.savetxt(run/f'pulse{j+1}.csv',np.c_[x,e,tor,xy],delimiter=',',header='t,error,torque,xy')
if not rows:raise SystemExit('No completed pairs')
with (dest/'metrics.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
for m in ['pid','original','matched']:
    a=[r for r in rows if r['mode']==m]
    if a:print(m,len(a),{k:round(float(np.mean([r[k] for r in a])),6) for k in values})
subprocess.run(['python3','-s','-c',"""
from pathlib import Path
import csv, numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
rows=list(csv.DictReader(open('metrics.csv')))
fig,ax=plt.subplots(2,2,figsize=(12,7),layout='constrained')
for m,label in [('pid','PID'),('original','INDI original'),('matched','INDI C')]:
 a=[np.loadtxt(Path('..')/r['run']/('pulse'+r['pulse']+'.csv'),delimiter=',') for r in rows if r['mode']==m]
 if not a:continue
 x,e,u,xy=np.mean(a,axis=0).T
 for axes,offset in zip(ax.T,[0,2]):
  for p,y in zip(axes,[e,u]):
   p.plot(x-offset,y,label=label)
   p.set_xlim(-.08,.8);p.axvline(0,ls=':',color='grey');p.grid(alpha=.2)
ax[0,0].set_title('Torque applied');ax[0,1].set_title('Torque removed (~2 s)')
ax[0,0].set_ylabel('Pitch rate error (rad/s)');ax[1,0].set_ylabel('Normalized torque')
ax[0,0].legend()
for p in ax[1]:p.set_xlabel('Relative time (s)')
fig.suptitle('x500 | Mean response to 0.03 Nm pitch pulses')
fig.savefig('comparison.png',dpi=145)
"""],cwd=dest,check=True)
print(dest)
