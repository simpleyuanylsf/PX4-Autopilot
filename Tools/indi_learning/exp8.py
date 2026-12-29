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

import sys,tempfile
p=argparse.ArgumentParser()
p.add_argument('mode',choices=['pid','original','matched'])
p.add_argument('--auto',action='store_true')
args=p.parse_args()
root=Path('/home/yuan/PX4-Autopilot')
build=root/'build/px4_sitl_default'
base=Path.home()/'px4-indi-runs/exp8'
base.mkdir(exist_ok=True,parents=True)
if subprocess.run(['pgrep','-x','px4'],stdout=subprocess.DEVNULL).returncode==0:
    sys.exit('请先关闭已有 PX4')
out=Path(tempfile.mkdtemp(dir=base,prefix=args.mode+'-'))
(base/'active').write_text(out.name)
print(out,flush=True)
shutil.copytree(build/'etc',out/'etc')
ld=out/'etc/logging'
ld.mkdir(exist_ok=True)
(ld/'logger_topics.txt').write_text(''.join(k+' 0 0\n' for k in 'vehicle_torque_setpoint vehicle_rates_setpoint vehicle_angular_velocity actuator_motors vehicle_local_position vehicle_local_position_setpoint vehicle_land_detected vehicle_status vehicle_attitude'.split()))
env=os.environ.copy()
env.update(PX4_SYS_AUTOSTART='4001',PX4_SIM_MODEL='gz_x500',PX4_GZ_WORLD='default',
           HEADLESS='1',PX4_GZ_NO_FOLLOW='1',GZ_PARTITION='exp8_'+out.name,
           PX4_GZ_MODELS=str(root/'Tools/simulation/gz/models'),
           PX4_GZ_WORLDS=str(root/'Tools/simulation/gz/worlds'),
           GZ_SIM_RESOURCE_PATH=str(root/'Tools/simulation/gz/models')+':'+str(root/'Tools/simulation/gz/worlds'),
           GZ_SIM_SYSTEM_PLUGIN_PATH=str(build/'src/modules/simulation/gz_plugins'),
           GZ_SIM_SERVER_CONFIG_PATH=str(root/'src/modules/simulation/gz_bridge/server.config'),
           PX4_PARAM_MC_INDI_EN=str(int(args.mode!='pid')),PX4_PARAM_MIS_TAKEOFF_ALT='3',
           PX4_PARAM_SDLOG_MODE='0',PX4_PARAM_SDLOG_PROFILE='131')
env.update(PX4_PARAM_MC_INDI_SYNC=str(int(args.mode=='matched')),PX4_PARAM_MC_INDI_G_P='230',PX4_PARAM_MC_INDI_G_R='100',PX4_PARAM_MC_INDI_G_Y='15',PX4_PARAM_MC_INDI_TAU='0.02',PX4_PARAM_MC_INDI_FILT='8',PX4_PARAM_MC_INDI_K_RP='8',PX4_PARAM_IMU_GYRO_CUTOFF='40',PX4_PARAM_IMU_DGYRO_CUTOFF='20')
if not args.auto:
    env.pop('HEADLESS',None)
    env.pop('PX4_GZ_NO_FOLLOW',None)
    os.chdir(out)
    os.execve(str(build/'bin/px4'),[str(build/'bin/px4'),str(out),'-s',str(build/'etc/init.d-posix/rcS'),'-w',str(out)],env)
console=(out/'console.log').open('w')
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
    pulse=subprocess.Popen(['python3',str(Path(__file__).with_name('exp8_pulse.py'))],stdin=subprocess.DEVNULL)
    while pulse.poll() is None: pump(.2)
    if pulse.returncode: print('Pulse failed')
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
