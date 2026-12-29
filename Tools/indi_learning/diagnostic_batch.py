from pathlib import Path
import subprocess,json
root=Path('/home/yuan/PX4-Autopilot')
out=Path('/home/yuan/px4-indi-runs/diagnosis_01');out.mkdir(exist_ok=False)
cases=[('nw_indi_hover', 'indi', []),('nw_indi_pulse','indi',['--pitch-pulse']),('nw_pid_pulse','pid',['--pitch-pulse']),('nw_gp200','indi',['--pitch-pulse','--param','MC_INDI_G_P=200']),('nw_filt4','indi',['--pitch-pulse','--param','MC_INDI_FILT=4']),('nw_tau10','indi',['--pitch-pulse','--param','MC_INDI_TAU=0.01'])]
results=[]
for name,controller,extra in cases:
 print('START',name,flush=True)
 with (out/(name+'.txt')).open('w') as f:
  r=subprocess.run(['python3',str(root/'Tools/indi_learning/run_diagnostic.py'),'--controller',controller,'--name',name,*extra],stdout=f,stderr=subprocess.STDOUT,timeout=300)
 results.append({'name':name,'exit_code':r.returncode})
 (out/'runs.json').write_text(json.dumps(results,indent=2))
 print('END',name,r.returncode,flush=True)
 if r.returncode: print((out/(name+'.txt')).read_text()[-2000:],flush=True)
