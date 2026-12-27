#!/usr/bin/env python3
"""Read each trial's ULog and report tracking errors over its hover window."""
from pathlib import Path
import json
import sys
import numpy as np
from pyulog import ULog

base=Path('/home/yuan/px4-indi-runs')
rows=[]
plot='--plot' in sys.argv
if plot:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True)
curves=[]
for run in sorted(base.iterdir()):
    if not (run/'SUCCESS').exists(): continue
    if 'wrench' in run.name and not (run/'trial.json').exists(): continue
    logs=list(run.glob('log/**/*.ulg'))
    if len(logs)!=1: continue
    events=json.loads((run/'events.json').read_text())
    byname={e['event']:e for e in events}
    start=byname['hover_start']['position']['time_boot_ms']/1000
    end=byname['hover_end']['position']['time_boot_ms']/1000
    u=ULog(str(logs[0]))
    def ds(name): return u.get_dataset(name).data
    def aligned(data,field,t): return np.interp(t,data['timestamp']/1e6,data[field])
    pos=ds('vehicle_local_position'); sp=ds('vehicle_local_position_setpoint')
    t=pos['timestamp']/1e6; mask=(t>=start)&(t<=end)
    poserr=np.sqrt(sum((pos[a]-aligned(sp,a,t))**2 for a in ['x','y']))
    rates=ds('vehicle_angular_velocity'); rsp=ds('vehicle_rates_setpoint')
    rt=rates['timestamp']/1e6; rm=(rt>=start)&(rt<=end)
    rateerr=np.sqrt(sum((rates[f'xyz[{i}]']-aligned(rsp,a,rt))**2 for i,a in enumerate(['roll','pitch','yaw'])))
    torque=ds('vehicle_torque_setpoint'); tt=torque['timestamp']/1e6; tm=(tt>=start)&(tt<=end)
    maxtorque=np.max(np.stack([np.abs(torque[f'xyz[{i}]'][tm]) for i in range(3)]))
    row={'trial':run.name,'hover_seconds':round(end-start,2),
         'horizontal_error_rms_m':float(np.sqrt(np.mean(poserr[mask]**2))),
         'horizontal_error_max_m':float(np.max(poserr[mask])),
         'rate_error_vector_rms_rad_s':float(np.sqrt(np.mean(rateerr[rm]**2))),
         'max_abs_normalized_torque':float(maxtorque),
         'indi_activation_logged':any('INDI SITL rate control active' in m.message for m in u.logged_messages),
         'ulog':str(logs[0])}
    rows.append(row)
    if 'wrench' in run.name:
        curves.append({'trial':run.name,'position_t':(t[mask]-start).tolist(),'position_error':poserr[mask].tolist(),
                       'rate_t':(rt[rm]-start).tolist(),'rate_error':rateerr[rm].tolist(),
                       'torque_t':(tt[tm]-start).tolist(),'roll_torque':torque['xyz[0]'][tm].tolist(),
                       'edges':[byname[e]['position']['time_boot_ms']/1000-start for e in ['disturbance_start','disturbance_end']]})
    if plot and 'wrench' in run.name:
        axes[0].plot(t[mask]-start,poserr[mask],label=run.name)
        axes[1].plot(rt[rm]-start,rateerr[rm],label=run.name)
        axes[2].plot(tt[tm]-start,torque['xyz[0]'][tm],label=run.name)
        for ev in ['disturbance_start','disturbance_end']:
            tx=byname[ev]['position']['time_boot_ms']/1000-start
            for ax in axes: ax.axvline(tx,color='grey',alpha=.25)
if plot:
    for ax,label in zip(axes,['Horizontal tracking error (m)','Rate error norm (rad/s)','Roll normalized torque']):
        ax.set_ylabel(label); ax.grid(alpha=.25)
        if ax.lines: ax.legend()
    axes[2].set_xlabel('Seconds after hover window starts')
    fig.suptitle('x500 SITL: 2 N lateral force + 0.08 Nm roll torque, 6 s pulse\nSingle trials; not a wind-speed benchmark')
    fig.tight_layout(); fig.savefig(base/'comparison.png',dpi=160)
(base/'curves.json').write_text(json.dumps(curves))
(base/'results.json').write_text(json.dumps(rows,indent=2))
print(json.dumps(rows,indent=2))
