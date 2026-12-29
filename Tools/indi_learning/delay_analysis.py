"""Run python3 delay_analysis.py delay01 in Ubuntu (pyulog and numpy)."""
from pathlib import Path
import sys,json,numpy as np
from pyulog import ULog
out=Path(sys.argv[1])
if not out.is_dir():out=Path.home()/'px4-indi-runs'/out
u=ULog(str(next(out.glob('log/*/*.ulg'))))
d=lambda k:u.get_dataset(k).data
r,i=[np.loadtxt(out/(s+'.csv'),delimiter=',') for s in ['rotor','imu']]
e=json.loads((out/'events.json').read_text())
stamp=lambda a:a['position']['time_boot_ms']*1000
events={a['event']:stamp(a) for a in e}
t=np.arange(events['hover_start']+200000,events['hover_end']-200000,4000)
assert np.all(np.isin(t,r[:,0])) and np.all(np.isin(t,i[:,0])), 'Missing Gazebo samples'
def sample(a,k):
 return np.interp(t,a['timestamp'],a[k],left=np.nan,right=np.nan)
def mat(name,key):
 return np.array([sample(d(name),key+'[%d]'%j) for j in range(4)]).T
cmd=mat("actuator_outputs","output")
mot=mat("actuator_motors","control")*850+150
v=np.stack([np.interp(t,r[:,0],row) for row in r.T[1:]],1)
dv=np.diff(v,axis=0)
inv=v[:-1]+dv/(1-np.exp(-.004/np.where(dv>0,.0125,.025)))
def diff(a):return a@np.array([1,-1,1,-1])/4
tx=sample(d("vehicle_torque_setpoint"),"xyz[1]")*850/np.sqrt(2)
gy=sample(d("sensor_gyro"),"y")
raw=np.interp(t,i[:,0],i[:,1])
q=sample(d("vehicle_angular_velocity"),"xyz[1]")
acc=sample(d("vehicle_angular_velocity"),"xyz_derivative[1]")
edges=[a['position']['time_boot_ms']*1000 for a in e if a['event'].startswith(('on','off'))]
segments=[np.where((t>a+100000)&(t<b-80000))[0] for a,b in zip(edges,edges[1:])]
def detrend(a):
 x=np.arange(len(a))
 return a-np.polyval(np.polyfit(x,a,1),x)
def score(lag,fixed=None):
 Y=[];Z=[]
 for idx in segments:
  Y.extend(detrend(gy[idx]))
  Z.extend(detrend(.004*np.cumsum(eff[idx-lag])))
 y,z=np.array(Y),np.array(Z)
 g=y@z/(z@z) if fixed is None else fixed
 return g,np.std(y-g*z)
eff=diff(v**2)/(2*769.17*850/np.sqrt(2))

def valid(topic):return np.isin(t,d(topic)['timestamp'])
ok=valid('sensor_gyro')
print('gyro valid',ok.mean(),'matched',np.mean(abs(raw[ok]-gy[ok])<1e-6))
T=d('vehicle_torque_setpoint')
mask=(T['timestamp']>=t[0])&(T['timestamp']<=t[-1])
print('torque publish - gyro sample (us)',np.unique(T['timestamp'][mask]-T['timestamp_sample'][mask],return_counts=True))
gyro=gy
gy=raw
def motorcost(n):
 k=np.arange(4,len(t)-5)
 k=k[valid('vehicle_torque_setpoint')[k]]
 return np.std(tx[k]-diff(inv)[k+n])
print('extra motor ticks 0..3, residual rad/s',np.round([motorcost(n) for n in range(4)],6))
print('time-aligned samples torque and motors',np.mean(valid('actuator_motors')[valid('vehicle_torque_setpoint')]))
print('US median/maximum intervals')
for name in ['vehicle_torque_setpoint','actuator_motors','actuator_outputs','sensor_gyro','vehicle_angular_velocity']:
 dt=np.diff(t[valid(name)])
 print(name,np.median(dt),max(dt))
scores=np.array([score(n) for n in range(6)])
print('rotor -> IMU lag ticks, fitted gain, RMSE rad/s')
print(np.column_stack([np.arange(6),scores]))
fixed=np.array([score(n,229.36)[1] for n in range(6)])
print('fixed G=229.36 RMSE',fixed)
parts=segments
for segments in [parts[::2],parts[1::2]]:
 print('subset best tick',np.argmin([score(n)[1] for n in range(6)]))
segments=parts
# Digital filter phase at 8 Hz, verified from contiguous logged samples.
m=valid('vehicle_angular_velocity')&ok
win=m[2:]&m[1:-1]&m[:-2]
z=np.exp(-2j*np.pi*8*.004)
def phase(h):return -np.angle(h)/(2*np.pi*8)*1000
X=np.stack([gy[2:],gy[1:-1],gy[:-2],q[1:-1],q[:-2]],1)
a,b,c,f,g=np.linalg.lstsq(X[win],q[2:][win],rcond=None)[0]
H=(a+b*z+c*z*z)/(1-f*z-g*z*z)
alpha=np.linalg.lstsq((np.diff(q)[1:]/.004-acc[1:-1])[win,None],np.diff(acc)[1:][win],rcond=None)[0][0]
def lp(k):return k/(1-(1-k)*z)
beta=.004/(.004+1/(2*np.pi*u.initial_parameters['MC_INDI_FILT']))
print('D alpha',alpha,'phase ms @8Hz: gyro, derivative difference, D lowpass, INDI')
print(np.round([phase(H),2,phase(lp(alpha)),phase(lp(beta))],3))
print('GZ joint tick to raw gyro best',np.argmin(scores[:,1]),'ticks')
np.savetxt(out/'delay_scores.csv',np.c_[np.arange(6)*4,scores,fixed],delimiter=',',header='lag_ms,gain,rmse,rmse_fixed',comments='')
np.savetxt(out/'aligned.csv',np.c_[(t-events['on0'])/1000,tx,diff(v),gy,q,acc],delimiter=',',header='ms_from_on0,cmd_rotor_diff,actual_rotor_diff,gyro,rate,accel',comments='')
