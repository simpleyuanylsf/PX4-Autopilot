"""Fixed single rotor SITL bench. Run with python3 -s."""
import os, signal, subprocess, time, tempfile, csv, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path.home()/'PX4-Autopilot/Tools/simulation/gz/models'
base=Path.home()/'px4-indi-runs/motor_step'
base.mkdir(parents=True,exist_ok=True)
out=Path(tempfile.mkdtemp(dir=base,prefix=time.strftime('%Y%m%d-%H%M%S-')))
print('结果目录',out,flush=True)
os.environ['GZ_PARTITION']='bench_'+out.name
from gz.transport13 import Node
from gz.msgs10.model_pb2 import Model
from gz.msgs10.actuators_pb2 import Actuators
sdf=ET.fromstring("""<sdf version="1.9"><world name="bench">
<physics name="step" type="ignored"><max_step_size>0.0005</max_step_size><real_time_factor>0.5</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<model name="x500">
<joint name="mount" type="fixed"><parent>world</parent><child>base_link</child></joint>
<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"><joint_name>rotor_0_joint</joint_name><topic>/bench/state</topic></plugin>
</model></world></sdf>""")
model=sdf.find('world/model')
for elem in ET.parse(root/'x500_base/model.sdf').find('model'):
    if elem.get('name') in ['base_link','rotor_0','rotor_0_joint']:
        for child in list(elem):
            if child.tag in ('visual','collision','sensor','light'): elem.remove(child)
        model.append(elem)
motor=next(p for p in ET.parse(root/'x500/model.sdf').findall('model/plugin') if p.findtext('motorNumber')=='0')
model.append(motor)
scale=float(motor.findtext('rotorVelocitySlowdownSim'))
ET.ElementTree(sdf).write(out/'bench.sdf')
samples=[]
def receive(m):
    for j in m.joint:
        if j.name=='rotor_0_joint':
            samples.append((m.header.stamp.sec+m.header.stamp.nsec*1e-9,j.axis1.velocity*scale))
node=Node()
node.subscribe(Model,'/bench/state',receive)
pub=node.advertise('/x500/command/motor_speed',Actuators)
proc=subprocess.Popen(['gz','sim','-s','-r',str(out/'bench.sdf')],stdout=(out/'gz.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
def wait(test):
    deadline=time.monotonic()+15
    while not test():
        if proc.poll()!=None or time.monotonic()>deadline:
            print(node.topic_list(),len(samples),pub.has_connections())
            raise RuntimeError('请检查 '+str(out/'gz.log'))
        time.sleep(.003)
def step(speed):
    start=samples[-1][0]
    assert pub.publish(Actuators(velocity=[speed]))
    wait(lambda:samples[-1][0]>start+.35)
    print(f'目标 {speed} rad/s，实测 {samples[-1][1]:.2f}',flush=True)
    return start
def prompt(msg):
    if '--auto' not in sys.argv: input(msg+'，按回车执行 > ')
try:
    wait(lambda:samples and pub.has_connections())
    step(600)
    prompt('加速 600 → 800 rad/s')
    up=step(800)
    prompt('减速 800 → 600 rad/s')
    down=step(600)
finally:
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try: proc.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(5)
t,w=np.array(samples).T
np.savetxt(out/'speed.csv',np.c_[t,w],delimiter=',',header='sim_s,rotor_rad_s',comments='')
fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
with (out/'result.csv').open('w') as f:
    writer=csv.writer(f)
    writer.writerow(['direction','send_est_s','start_rad_s','end_rad_s','t10_ms','t90_ms','tau_ms','target_rad_s','tau_fit_ms'])
    for ax,start,title in zip(axes,[up,down],['Up','Down']):
        a=np.median(w[(t>start-.06)&(t<start)])
        b=np.median(w[(t>start+.25)&(t<start+.34)])
        assert abs(b-a)>190 and abs(b-a)<210,(a,b)
        mask=(t>=start-.01)&(t<start+.16)
        x=(t[mask]-start)*1000
        y=w[mask]
        r=(y-a)/(b-a)
        def cross(level):
            i=np.flatnonzero(r>=level)[0]
            return np.interp(level,r[i-1:i+1],x[i-1:i+1])
        lo,hi=cross(.1),cross(.9)
        tau=(hi-lo)/np.log(9)
        mid=(r>.1)&(r<.9)
        fit=-1/np.polyfit(x[mid],np.log(1-r[mid]),1)[0]
        target=a+(1-np.exp(-1))*(b-a)
        writer.writerow([title,start,a,b,lo,hi,tau,target,fit])
        print(f'{title}: t10={lo:.3f} ms, t90={hi:.3f} ms, tau={tau:.3f} ms, fit={fit:.3f} ms, 63.2%={target:.2f} rad/s')
        ax.plot(x,y,color='#126386',lw=2)
        ax.scatter([lo,hi,cross(1-np.exp(-1))],[a+.1*(b-a),a+.9*(b-a),target],color='#c54e27',zorder=3)
        for level,label in [(.1,'10%'),(.9,'90%'),(1-np.exp(-1),'63.2%')]:
            ax.annotate(label,(cross(level),a+level*(b-a)),xytext=(8,-5),textcoords='offset points')
        ax.set(title=f'{title}   |   tau = {tau:.2f} ms',xlabel='Time from estimated command (ms)',ylabel='Rotor speed (rad/s)')
        ax.grid(alpha=.2)
fig.savefig(out/'step.png',dpi=150)
print('模型参考值 ms:',[float(motor.findtext('timeConstant'+k))*1000 for k in ['Up','Down']])
