from pathlib import Path
import subprocess,json
root=Path('/home/yuan/PX4-Autopilot');out=Path('/home/yuan/px4-indi-runs/diagnosis_01')
cases=[('nw_default_repeat','indi',[]),('nw_gp230_hover','indi',['--param','MC_INDI_G_P=230']),('nw_gp230_pulse','indi',['--pitch-pulse','--param','MC_INDI_G_P=230']),('nw_gp230_repeat','indi',['--pitch-pulse','--param','MC_INDI_G_P=230'])]
results=[]
for name,controller,extra in cases:
 print('START',name,flush=True)
 with (out/(name+'.txt')).open('w') as f:
  r=subprocess.run(['python3',str(root/'Tools/indi_learning/run_diagnostic.py'),'--controller',controller,'--name',name,*extra],stdout=f,stderr=subprocess.STDOUT,timeout=300)
 results.append({'name':name,'exit_code':r.returncode});(out/'repeat_runs.json').write_text(json.dumps(results,indent=2))
 print('END',name,r.returncode,flush=True)
 if r.returncode: print((out/(name+'.txt')).read_text()[-2000:],flush=True)
