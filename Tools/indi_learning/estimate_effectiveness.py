from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np,json
root=Path('/home/yuan/PX4-Autopilot')
model=ET.parse(root/'Tools/simulation/gz/models/x500_base/model.sdf').getroot().find('model')
parts=[]
for link in model.findall('link'):
 inertial=link.find('inertial')
 if inertial is None:continue
 pose=np.array([float(x) for x in link.findtext('pose','0 0 0 0 0 0').split()])
 ip=np.array([float(x) for x in inertial.findtext('pose','0 0 0 0 0 0').split()])
 assert np.allclose(pose[3:],0) and np.allclose(ip[3:],0)
 mass=float(inertial.findtext('mass'));ii=inertial.find('inertia')
 inertia=np.array([[float(ii.findtext(k,'0')) for k in row] for row in [['ixx','ixy','ixz'],['ixy','iyy','iyz'],['ixz','iyz','izz']]])
 parts.append((mass,pose[:3]+ip[:3],inertia))
mass=sum(p[0] for p in parts);com=sum(m*p for m,p,I in parts)/mass
J=sum(I+m*(np.dot(p-com,p-com)*np.eye(3)-np.outer(p-com,p-com)) for m,p,I in parts)
# PX4 configured rotor geometry, rows roll/pitch/yaw/thrust in FRD.
x=np.array([.13,-.13,.13,-.13]);y=np.array([.22,-.20,-.22,.20]);km=np.array([.05,.05,-.05,-.05])
A=np.stack([-y,x,km,-np.ones(4)]);B=np.linalg.inv(A)
scale=max(np.linalg.norm(B[:,0])/np.sqrt(2),np.linalg.norm(B[:,1])/np.sqrt(2))
B[:,:2]/=scale;B[:,2]/=B[:,2].max();B[:,3]/=np.mean(abs(B[:,3]))
kf=8.54858e-6;omega=np.sqrt(mass*9.8/(4*kf));dT=2*kf*omega*850
positions=np.array([[float(v) for v in model.find(f"link[@name='rotor_{i}']").findtext('pose').split()[:3]] for i in range(4)])
positions=(positions-com)*np.array([1,-1,-1])
physical=np.stack([-positions[:,1],positions[:,0]])
G=physical@B[:,:2]*dT/np.diag(J)[:2,None]
result={'assumptions':'Unsaturated level hover, THR_MDL_FAC=0, speed command=150+850*actuator_control; static Jacobian, not dynamic identification.',
 'mass_kg':mass,'inertia_diagonal':np.diag(J).tolist(),'hover_rotor_speed_rad_s':float(omega),'normalized_motor_mix_roll_pitch':B[:,:2].tolist(),'G_roll_pitch_static':G.tolist()}
print(json.dumps(result,indent=2));Path('/home/yuan/px4-indi-runs/diagnosis_01/physical_estimate.json').write_text(json.dumps(result,indent=2))
