"""Gazebo-only x500 yaw identification, run with python3 -s."""
import os, signal, subprocess, time, tempfile, csv, argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser()
p.add_argument('--auto',action='store_true')
p.add_argument('--speed',type=float,default=769.17)
args=p.parse_args()
if not 600<=args.speed<=850: p.error('600..850 rad/s')
w0=args.speed
root=Path.home()/'PX4-Autopilot/Tools/simulation/gz/models'
base=Path.home()/'px4-indi-runs/yaw_g'
base.mkdir(parents=True,exist_ok=True)
out=Path(tempfile.mkdtemp(dir=base,prefix=time.strftime('%Y%m%d-%H%M%S-')))
print('偏航实验目录',out,flush=True)
os.environ['GZ_PARTITION']='yaw_'+out.name
from gz.transport13 import Node
from gz.msgs10.model_pb2 import Model
from gz.msgs10.actuators_pb2 import Actuators
sdf=ET.fromstring("""<sdf version="1.9"><world name="bench">
<physics name="step" type="ignored"><max_step_size>0.0005</max_step_size><real_time_factor>0.5</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<model name="x500">
<joint name="yaw" type="revolute"><parent>world</parent><child>base_link</child>
<axis><xyz>0 0 -1</xyz><limit><lower>-100</lower><upper>100</upper></limit></axis></joint>
<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"><topic>/bench/state</topic></plugin>
</model></world></sdf>""")
model=sdf.find('world/model')
parts=ET.parse(root/'x500_base/model.sdf').find('model')
mass=moment=0
for elem in parts:
    if elem.tag not in ('link','joint'): continue
    if elem.tag=='link':
        m=float(elem.findtext('inertial/mass'))
        mass+=m
        moment+=m*sum(float(elem.findtext(k,'0 0 0').split()[2]) for k in ['pose','inertial/pose'])
    for child in list(elem):
        if child.tag in ('visual','collision','sensor','light'): elem.remove(child)
    model.append(elem)
ET.SubElement(model.find('joint'),'pose').text=f'0 0 {moment/mass} 0 0 0'
motors=[e for e in ET.parse(root/'x500/model.sdf').findall('model/plugin') if e.find('motorNumber') is not None]
assert len(motors)==4
model.extend(motors)
scale=float(motors[0].findtext('rotorVelocitySlowdownSim'))
ET.ElementTree(sdf).write(out/'bench.sdf')
# 4001_gz_x500 normalized yaw allocation, linear motor mapping (THR_MDL_FAC=0)
# FRD geometry of PX4 4001, separate from SDF physical rotor arms.
x=np.array([.13,-.13,.13,-.13])
y=np.array([.22,-.20,-.22,.20])
km=np.array([.05,.05,-.05,-.05])
B=np.linalg.inv(np.stack([-y,x,km,-np.ones(4)]))
mix=B[:,2]/max(abs(B[:,2]))
direction=np.array([1.,1.,-1.,-1.])
assert all(e.findtext('turningDirection')==('ccw' if int(e.findtext('motorNumber'))<2 else 'cw') for e in motors)
print("偏航分配系数",mix)
span=850.
samples=[]
def receive(m):
    j={a.name:a.axis1.velocity for a in m.joint}
    samples.append((m.header.stamp.sec+m.header.stamp.nsec*1e-9,j['yaw'],*[abs(j[f'rotor_{i}_joint'])*scale for i in range(4)]))
node=Node()
node.subscribe(Model,'/bench/state',receive)
pub=node.advertise('/x500/command/motor_speed',Actuators)
if not args.auto: input(f'按回车启动四电机台架，基准 {w0} rad/s > ')
proc=subprocess.Popen(['gz','sim','-s','-r',str(out/'bench.sdf')],stdout=(out/'gz.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
def wait(test):
    deadline=time.monotonic()+15
    while not test():
        if proc.poll()!=None or time.monotonic()>deadline: raise RuntimeError(out/'gz.log')
        time.sleep(.002)
def step(u,duration):
    t=samples[-1][0]
    if not pub.publish(Actuators(velocity=(w0+span*mix*u).tolist())): raise RuntimeError('publish')
    wait(lambda:samples[-1][0]>=t+duration)
    return t
events=[]
try:
    wait(lambda:samples and pub.has_connections())
    step(0,.4)
    print('实测转速',np.round(samples[-1][2:],2),flush=True)
    if not args.auto: input('回车运行 12 次偏航阶跃 > ')
    for amp in [.005,.010,.015]:
        for sign in [1,-1,-1,1]:
            u=amp*sign
            events.append((step(u,.22),u))
            step(0,.18)
finally:
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try: proc.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(5)
data=np.asarray(samples)
np.savetxt(out/'raw.csv',data,delimiter=',',header='sim_s,r_rad_s,w0,w1,w2,w3',comments='')
t,rate=data[:,:2].T
# Infer delivered differential input from measured rotor speeds, normalized at w0.
eff=((data[:,2:]**2-w0**2)/(2*w0*span))@direction/(mix@direction)
# Full trajectory: r_dot = G*eff + H*d(rotor differential)/dt - D*r + bias.
def integral(v):
    return np.r_[0,np.cumsum(np.diff(t)*(v[:-1]+v[1:])/2)]
rotor_diff=data[:,2:]@direction/(span*(mix@direction))
X=np.column_stack((integral(eff),rotor_diff,-integral(rate),t,np.ones(len(t))))
fits=[]
for seg in [slice(None),slice(0,len(t)//2),slice(len(t)//2,None)]:
    coef,_,rank,_=np.linalg.lstsq(X[seg],rate[seg],rcond=None)
    if rank<5: raise RuntimeError('Insufficient excitation')
    fits.append([*coef,np.mean((X[seg]@coef-rate[seg])**2)**.5])
np.savetxt(out/'damping.csv',fits,delimiter=',',header='G,H,D,bias,offset,rmse',comments='')
full_g=fits[0][0]
rows=[]
for start,u in events:
    x=t-start
    def slope(a,b):
        m=(x>a)&(x<b)
        return np.polyfit(x[m],rate[m],1)[0]
    bias=slope(-.055,-.005)
    late=(slope(.14,.21)-bias)/u
    mask=(x>=-.005)&(x<.21)
    ts=x[mask]
    v=eff[mask]
    z=np.r_[0,np.cumsum(np.diff(ts)*(v[:-1]+v[1:])/2)]
    y=rate[mask]-bias*ts
    # Rotor acceleration can also transfer angular momentum to the frame.
    dv=(data[mask,2:]-w0)@direction/(span*(mix@direction))
    g,h,c=np.linalg.lstsq(np.column_stack((z,dv,np.ones(len(z)))),y,rcond=None)[0]
    rms=np.mean((y-c-g*z-h*dv)**2)**.5
    rows.append([start,u,late,g,rms,np.diff(ts).max(),h])
    if u==.01 and len(rows)==5:
        example=ts,v,rate[mask],c+g*z+h*dv+bias*ts
rows=np.array(rows)
np.savetxt(out/'result.csv',rows,delimiter=',',header='send_est_s,u,G_late,G_dynamic,r_fit_rmse,max_dt_s,G_rate_term',comments='')
print('u    后段斜率法G    动态拟合G')
for r in rows: print('%+.3f    %.3f    %.3f'%tuple(r[1:4]))
print('后段法和动态法的平均值、标准差',rows[:,2:4].mean(0),rows[:,2:4].std(0),'max gap',max(rows[:,5]),'max rms',max(rows[:,4]))
ts,v,y,pred=example
fig,ax=plt.subplots(3,1,figsize=(9,8),layout='constrained')
ax[0].plot(ts*1000,v,label='Measured rotor differential (normalized)')
ax[0].step(ts*1000,.01*(ts>=0),where='post',ls='--',label='Command (estimated timing)')
ax[0].set(ylabel='Yaw input',xlabel='Time (ms)')
ax[1].plot(ts*1000,y,label='Gazebo yaw rate',lw=3)
ax[1].plot(ts*1000,pred,'--',label='Integrated fit')
ax[1].axvspan(140,210,color='gray',alpha=.15,label='Late slope window')
ax[1].set(ylabel='Yaw rate (rad/s)',xlabel='Time (ms)')
ax[2].scatter(rows[:,1],rows[:,2],label='Late slope')
ax[2].scatter(rows[:,1],rows[:,3],marker='x',label='Dynamic fit')
ax[2].axhline(15,ls='--',color='gray',label='Current parameter 15')
ax[2].axhline(full_g,color='green',label='Full fit with damping')
ax[2].set(xlabel='Normalized yaw command',ylabel='G (rad/s² per unit)')
for a in ax: a.legend(fontsize=8);a.grid(alpha=.2)
for a in [.005,.01,.015]:
    sel=np.isclose(abs(rows[:,1]),a)
    print(f'幅值 {a:.3f} 动态 G 均值 {rows[sel,3].mean():.3f}')
for sign in [1,-1]:
    print('方向',sign,'动态均值',rows[rows[:,1]*sign>0,3].mean())
print('含阻尼 G（全段、前半、后半）',np.round(np.array(fits)[:,0],4))
print('阻尼 D=%.4f /s，含阻尼 G 相对 15 的偏差 %+.2f%%'%(fits[0][2],(full_g/15-1)*100))
fig.savefig(out/'yaw.png',dpi=150)
