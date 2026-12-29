#!/usr/bin/env python3
"""Isolated x500 SITL takeoff/hover/disturbance/landing trial; never hardware."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import re
import subprocess
import time
from pymavlink import mavutil

p=argparse.ArgumentParser()
p.add_argument('--controller',choices=['pid','indi'],required=True)
p.add_argument('--name',required=True)
p.add_argument('--disturbance',choices=['none','wrench'],default='none')
p.add_argument('--param',action='append',default=[])
p.add_argument('--pitch-pulse',action='store_true')
args=p.parse_args()
overrides={}
for item in args.param:
    key,value=item.split('=',1)
    if key not in ['MC_INDI_G_P','MC_INDI_FILT','MC_INDI_TAU','MC_INDI_K_RP']: p.error('Unsupported diagnostic parameter')
    number=float(value)
    if not (number>0 and number<1000): p.error('Invalid diagnostic parameter')
    overrides[key]=value
if not re.fullmatch(r'[A-Za-z0-9_-]+',args.name): p.error('Use a simple, unique trial name')
root=Path('/home/yuan/PX4-Autopilot')
build=root/'build/px4_sitl_default'
out=Path('/home/yuan/px4-indi-runs')/args.name
# Check prerequisites before creating a directory: a rejected launch must not
# consume the trial name. Never overwrite an existing experiment's data.
if out.exists():
    p.error(f'Trial directory already exists: {out}. Existing data was kept; choose a new --name.')
if subprocess.run(['pgrep','-x','px4'],stdout=subprocess.DEVNULL).returncode==0:
    p.error('An existing PX4 process is running. Exit that simulation before starting a trial.')
out.parent.mkdir(parents=True,exist_ok=True)
try:
    out.mkdir(exist_ok=False)
except FileExistsError:
    p.error(f'Trial directory already exists: {out}. Existing data was kept; choose a new --name.')
shutil.copytree(build/'etc',out/'etc')
logdir=out/'etc/logging'
logdir.mkdir(exist_ok=True)
(logdir/'logger_topics.txt').write_text(''.join(k+' 0 0\n' for k in 'vehicle_torque_setpoint actuator_motors actuator_outputs sensor_gyro vehicle_angular_velocity vehicle_angular_velocity_groundtruth vehicle_rates_setpoint vehicle_local_position vehicle_land_detected vehicle_status vehicle_thrust_setpoint'.split()))
sources=root/'Tools/simulation/gz/models'
(out/'models/x500').mkdir(parents=True)
model=(sources/'x500/model.sdf').read_text()
extra='<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"><topic>/delay/joints</topic></plugin>'
(out/'models/x500/model.sdf').write_text(model.replace('</model>',extra+'</model>'))

env=os.environ.copy()
env.update(PX4_SYS_AUTOSTART='4001',PX4_SIM_MODEL='gz_x500',PX4_GZ_WORLD='default',
           HEADLESS='1',PX4_GZ_NO_FOLLOW='1',GZ_PARTITION='indi_learning_'+args.name,
           PX4_GZ_MODELS=str(out/'models'),
           PX4_GZ_WORLDS=str(root/'Tools/simulation/gz/worlds'),
           GZ_SIM_RESOURCE_PATH=str(root/'Tools/simulation/gz/models')+':'+str(root/'Tools/simulation/gz/worlds'),
           GZ_SIM_SYSTEM_PLUGIN_PATH=str(build/'src/modules/simulation/gz_plugins'),
           GZ_SIM_SERVER_CONFIG_PATH=str(root/'src/modules/simulation/gz_bridge/server.config'),
           PX4_PARAM_MC_INDI_EN=str(int(args.controller=='indi')),PX4_PARAM_MIS_TAKEOFF_ALT='3',
           PX4_PARAM_SDLOG_MODE='0',PX4_PARAM_SDLOG_PROFILE='131')
env.update({'PX4_PARAM_'+k:v for k,v in overrides.items()})
console=(out/'console.log').open('w')
os.environ['GZ_PARTITION']=env['GZ_PARTITION']
from gz.transport13 import Node
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.entity_pb2 import Entity
node=Node()
from gz.msgs10.model_pb2 import Model
from gz.msgs10.imu_pb2 import IMU
import numpy as np
joints=[];imus=[]
def us(m):return m.header.stamp.sec*1000000+m.header.stamp.nsec//1000
def joint(m):
    rates={j.name:abs(j.axis1.velocity)*10 for j in m.joint}
    joints.append([us(m)]+[rates[f'rotor_{i}_joint'] for i in range(4)])
def imu(m):imus.append([us(m),-m.angular_velocity.y])
node.subscribe(Model,'/delay/joints',joint)
node.subscribe(IMU,'/world/default/model/x500_0/link/base_link/sensor/imu_sensor/imu',imu)
args.pitch_pulse=True

wrench_pub=node.advertise('/world/default/wrench/persistent',EntityWrench)
clear_pub=node.advertise('/world/default/wrench/clear',Entity)
(out/'trial.json').write_text(json.dumps({**vars(args),'protocol':'delay_v1'},indent=2))
proc=subprocess.Popen([str(build/'bin/px4'),str(out),'-s',str(build/'etc/init.d-posix/rcS'),'-w',str(out),'-d'],
                      cwd=out,env=env,stdout=console,stderr=subprocess.STDOUT,start_new_session=True)
conn=mavutil.mavlink_connection('udpin:127.0.0.1:14550',source_system=255)
samples=[]; events=[]; latest={}; last_hb=0.; started=time.monotonic()

def pump(seconds):
    global last_hb
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if proc.poll() is not None: raise RuntimeError('PX4 exited; see console.log')
        now=time.monotonic()
        if now-last_hb>1:
            conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
            last_hb=now
        msg=conn.recv_match(blocking=True,timeout=.1)
        if msg:
            d=msg.to_dict(); typ=msg.get_type(); latest[typ]=d
            if typ in ['LOCAL_POSITION_NED','ATTITUDE','ATTITUDE_TARGET','HEARTBEAT','STATUSTEXT','COMMAND_ACK']:
                samples.append({'wall':now-started,**d})

def pump_sim(seconds):
    if 'LOCAL_POSITION_NED' not in latest: raise RuntimeError('No simulation clock telemetry')
    start=latest['LOCAL_POSITION_NED']['time_boot_ms']
    deadline=time.monotonic()+max(90,seconds*10)
    while latest['LOCAL_POSITION_NED']['time_boot_ms']-start < seconds*1000:
        if time.monotonic()>deadline: raise RuntimeError('Simulation clock stalled')
        pump(.05)

def cli(module,*argv):
    result=subprocess.run([str(build/'bin'/('px4-'+module)),*argv],env=env,cwd=out,text=True,capture_output=True,timeout=15)
    print(module,argv,result.returncode,result.stdout,result.stderr,flush=True)
    if result.returncode: raise RuntimeError('PX4 command failed')

def event(name):
    data={'event':name,'wall':time.monotonic()-started,'position':latest.get('LOCAL_POSITION_NED')}
    events.append(data); print(json.dumps(data),flush=True)

def wrench(clear=False):
    if clear:
        msg=Entity(); msg.name='x500_0::base_link'; msg.type=Entity.LINK
        ok=clear_pub.publish(msg)
    else:
        msg=EntityWrench(); msg.entity.name='x500_0::base_link'; msg.entity.type=Entity.LINK
        if args.pitch_pulse:
            msg.wrench.torque.y=.03
        else:
            msg.wrench.force.x=2.; msg.wrench.torque.x=.08
        ok=wrench_pub.publish(msg)
    if not ok: raise RuntimeError('Gazebo disturbance publication failed')

try:
    deadline=time.monotonic()+90
    while 'HEARTBEAT' not in latest and time.monotonic()<deadline: pump(.5)
    if 'HEARTBEAT' not in latest: raise RuntimeError('No SITL heartbeat')
    for mid in [32,30,83]:
        conn.mav.command_long_send(1,1,mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,0,mid,20000,0,0,0,0,0)
    pump(12)
    cli('param','show','MC_INDI_EN')
    cli('commander','arm')
    pump(1)
    cli('commander','takeoff')
    event('takeoff')
    deadline=time.monotonic()+50
    while time.monotonic()<deadline:
        pump(.5)
        lp=latest.get('LOCAL_POSITION_NED',{})
        if lp.get('z',0)<-2.5 and abs(lp.get('vz',99))<.25: break
    else: raise RuntimeError('Takeoff did not reach stable 3 m hover')
    pump_sim(5)
    event('hover_start')
    pump_sim(2)
    print('topics',node.topic_list(),len(joints),len(imus),flush=True)
    for i in range(6):
        wrench(); event('on'+str(i)); pump_sim(.65); wrench(True); event('off'+str(i)); pump_sim(1.15)
    pump_sim(3)
    event('hover_end')
    cli('commander','land')
    deadline=time.monotonic()+40
    while time.monotonic()<deadline:
        pump(.5)
        hb=latest.get('HEARTBEAT',{})
        if not hb.get('base_mode',128)&128: break
    else: raise RuntimeError('Did not disarm after landing')
    event('landed_disarmed')
    pump(2)
    (out/'SUCCESS').write_text('Takeoff, hover, landing and disarm completed.\n')
finally:
    (out/'telemetry.json').write_text(json.dumps(samples))
    (out/'events.json').write_text(json.dumps(events,indent=2))
    np.savetxt(out/'rotor.csv',np.asarray(joints),delimiter=',')
    np.savetxt(out/'imu.csv',np.asarray(imus),delimiter=',')
    conn.close()
    try: os.killpg(proc.pid,signal.SIGINT)
    except ProcessLookupError: pass
    try: proc.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
        proc.wait(timeout=8)
    # Only our own session/process group, never another running simulator.
    try: os.killpg(proc.pid,signal.SIGTERM)
    except ProcessLookupError: pass
    console.close()
    print('Saved trial:',out,flush=True)
