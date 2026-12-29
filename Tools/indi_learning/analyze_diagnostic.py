from pathlib import Path
import json
import numpy as np
from pyulog import ULog
base=Path('/home/yuan/px4-indi-runs'); rows=[]; curves={}
for run in sorted(base.glob('nw_*')):
 if not (run/'SUCCESS').exists():continue
 logs=list(run.glob('log/**/*.ulg'))
 if len(logs)!=1:continue
 u=ULog(str(logs[0]));d=lambda n:u.get_dataset(n).data
 ev={e['event']:e for e in json.loads((run/'events.json').read_text())}
 start=ev['hover_start']['position']['time_boot_ms']/1000;end=ev['hover_end']['position']['time_boot_ms']/1000
 t=np.arange(start,end,.01)
 def s(n,k,hold=False):
  z=d(n);ts=z['timestamp']/1e6
  return z[k][np.clip(np.searchsorted(ts,t,side='right')-1,0,len(ts)-1)] if hold else np.interp(t,ts,z[k])
 pitch=s('vehicle_angular_velocity','xyz[1]');sp=s('vehicle_rates_setpoint','pitch',True);e=pitch-sp
 tq=s('vehicle_torque_setpoint','xyz[1]');mot=np.stack([s('actuator_motors',f'control[{i}]',True) for i in range(4)])
 freq=np.fft.rfftfreq(len(t),.01);power=abs(np.fft.rfft((e-e.mean())*np.hanning(len(e))))**2;sel=(freq>=2)&(freq<20)
 xy=np.sqrt(sum((s('vehicle_local_position',k)-s('vehicle_local_position_setpoint',k,True))**2 for k in ['x','y']))
 row={'trial':run.name,'seconds':float(end-start),'pitch_rms':float(np.sqrt(np.mean(e**2))),'pitch_peak_error':float(np.max(abs(e))),
 'pitch_torque_peak':float(np.max(abs(tq))),'pitch_torque_limit_fraction':float(np.mean(abs(tq)>.499)),
 'motor_max':float(mot.max()),'xy_rms':float(np.sqrt(np.mean(xy**2))),
 'peak_frequency_hz':float(freq[sel][np.argmax(power[sel])]),
 'params':{k:v for k,v in u.initial_parameters.items() if k.startswith('MC_INDI')},'log':str(logs[0])}
 row['sensor_params']={k:u.initial_parameters.get(k) for k in ['IMU_DGYRO_CUTOFF','IMU_GYRO_CUTOFF','IMU_GYRO_RATEMAX','THR_MDL_FAC']}
 row['roll_rms']=float(np.sqrt(np.mean((s('vehicle_angular_velocity','xyz[0]')-s('vehicle_rates_setpoint','roll',True))**2)))
 row['yaw_rms']=float(np.sqrt(np.mean((s('vehicle_angular_velocity','xyz[2]')-s('vehicle_rates_setpoint','yaw',True))**2)))
 row['z_rms']=float(np.sqrt(np.mean((s('vehicle_local_position','z')-s('vehicle_local_position_setpoint','z',True))**2)))
 pulse=None
 if 'disturbance_start' in ev:
  st=ev['disturbance_start']['position']['time_boot_ms']/1000;en=ev['disturbance_end']['position']['time_boot_ms']/1000
  row['pulse_sim_seconds']=en-st
  pulse=[st-start,en-start]
  for name,mask in [('pre',t<st),('tail',t>en+5)]:row[name+'_pitch_rms']=float(np.sqrt(np.mean(e[mask]**2)))
 rows.append(row);curves[run.name]={'t':(t-start).tolist(),'pitch':pitch.tolist(),'sp':sp.tolist(),'torque':tq.tolist(),'xy':xy.tolist(),'motors':mot.tolist()}
 curves[run.name]['pulse']=pulse
out=base/'diagnosis_01';out.mkdir(exist_ok=True)
(out/'metrics.json').write_text(json.dumps(rows,indent=2));(out/'curves.json').write_text(json.dumps(curves))
for row in rows:print(json.dumps({k:v for k,v in row.items() if k not in ['params','log']}))
