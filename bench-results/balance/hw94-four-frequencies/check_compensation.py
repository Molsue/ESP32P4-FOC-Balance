from pathlib import Path
import csv,numpy as np
base=Path(__file__).resolve().parent
allh=[];freq=[];out=[]
for r in csv.DictReader((base/'runs.csv').open()):
 d=np.genfromtxt(base/r['file'],delimiter=',',names=True)
 t=d['t_s'];f=float(r['freq_Hz']);m=(t>=float(r['start_s']))&(t<float(r['end_s']))
 th=-d['pitch_rad'];rate=-d['rate_radps']
 w=(d['w_l_radps']+d['w_r_radps'])/2
 A=np.stack((t*0+1,np.cos(t*2*np.pi*f),np.sin(t*2*np.pi*f)),axis=1)
 B=np.linalg.lstsq(A[m],np.array([w-rate,th,d['vref_mps'],w,rate]).T[m],rcond=None)[0]
 z=B[1]-1j*B[2]
 H=z[1]/z[0]
 allh.append(H);freq.append(f)
 out.append([r['file'],f,abs(z[0]),abs(z[3]),abs(z[4]),abs(H),np.angle(H,deg=True)])
s=2j*np.pi*np.array(freq)
H=np.array(allh)
M=np.stack((s,-s*H,-H),axis=1)
v=s**2*H
k,d1,d0=np.linalg.lstsq(np.vstack([M.real,M.imag]),np.r_[v.real,v.imag],rcond=None)[0]
fit=k*s/(s*s+d1*s+d0)
loss=np.linalg.norm(H-fit)/np.linalg.norm(H)
print('Relative error in H=theta/(w-rate):',loss)
with (base/'compensation_check.csv').open('w',newline='') as fp:
 writer=csv.writer(fp)
 writer.writerow(['file','Hz','amp_equiv_rad_s','amp_w_rad_s','amp_theta_dot_rad_s','mag_H','phase_H_deg','abs_error','global_relative_error'])
 for row,error in zip(out,abs(H-fit)):writer.writerow(row+[error,loss])
