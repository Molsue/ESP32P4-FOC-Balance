import numpy as np, csv
from pathlib import Path
root=Path(__file__).resolve().parent
def measure(p):
 a=np.genfromtxt(p,delimiter=',',names=True)
 t=a['t_s']; w=np.c_[a['w_l_radps'],a['w_r_radps']]
 dt=np.diff(t)
 travel=np.vstack([np.zeros(2),32*np.cumsum(dt[:,None]*w[1:],axis=0)])
 x=travel.mean(1)
 theta=-np.rad2deg(a['pitch_rad'])
 cmd=a['wref_l_radps']
 f=a['vref_mps']*1e3
 j=np.argmin(abs(t-2))
 return a,t,dt,travel,x,theta,cmd,f,j

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont('C:/Windows/Fonts/msyh.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'pdf.fonttype':42,'font.size':10})
fig,axes=plt.subplots(1,2,figsize=(12.8,5.25))
fig.subplots_adjust(left=.079,right=.971,wspace=.25,top=.78,bottom=.22)
fig.suptitle('6 档实车记录   |   前 2 秒速度给定为零，四次都已沿同一方向行驶',fontsize=16,color='#153349',y=.957,weight='bold')
for ax in axes:
 ax.spines[['right','top']].set_visible(False)
 ax.spines[['left','bottom']].set_color('#8197a4')
 ax.tick_params(colors='#234559')
 ax.grid(axis='y',color='#dae4e8',lw=.8)
 ax.set_xlabel('接管时间（秒）')
 ax.axhline(0,lw=1,c='#688495')
ax,b=axes
ax.set(xlim=(0,2.42),ylim=(-79,8),xticks=[0,.5,1,1.5,2],ylabel='双轮平均累计轮程（毫米）')
ax.set_title('每次接管后的前 2 秒',loc='left',pad=12,weight='bold',color='#153349')
ax.axvline(2,color='#8b9daa',lw=.9,ls='--')
rows=[]
for p,c in zip(sorted(root.glob('hw9_*/trial.csv')),['#126d9a','#ce4c21','#6051b2','#087965']):
 a,t,dt,travel,x,theta,cmd,f,j=measure(p)
 with p.with_name('metadata.csv').open() as g:meta=next(csv.DictReader(g))
 n=int(p.parent.name.split('_')[1])
 assert max(abs(f[t<2]))==0
 ax.plot(t[:j+1],x[:j+1],color=c,lw=2)
 ax.scatter([2],[x[j]],s=18,color=c)
 ax.text(2.03,x[j]+{7:1.4,9:-.5,10:-.5,8:0}[n],f'{n}号 {x[j]:.1f}',color=c,fontsize=9,va='center')
 rows.append([n,meta['stop'],len(t),t[-1],x[j],*travel[-1],theta[-1],max(abs(theta)),cmd[j],f[-1]])
 if n==8:
  b.axvspan(2,2.4,color='#fcf0da')
  b.plot(t,f,color='#0a795e',lw=2,label='速度外环给定')
  b.plot(t,32.75*cmd,color='#ae4224',lw=1.1,label='轮速目标折算值')
  b.plot(t,32*(a['w_l_radps']+a['w_r_radps'])/2,color='#176b9c',lw=1.15,label='编码器平均轮速折算值')
b.set(xlim=(0,2.4),ylim=(-215,35),ylabel='速度（毫米/秒）')
b.set_title('8 号记录   |   2.39 秒后触发行程保护',loc='left',pad=12,weight='bold',color='#153349')
b.text(2.2,18,'预移动',ha='center',color='#99692e',fontsize=9)
b.legend(loc='lower left',frameon=True,framealpha=.96,fontsize=8.6)
fig.text(.08,.06,'轮程按半径 32 毫米由原始轮速积分，未补偿车身转动和打滑。负号代表程序定义的方向。轮速目标按固件系数 32.75 毫米换算。',fontsize=9,color='#3f5c6d')
fig.savefig(root/'startup_cn.png',dpi=190)
fig.savefig(root/'startup_cn.pdf')
with (root/'stop_summary.csv').open('w',encoding='utf-8-sig',newline='') as f:
 out=csv.writer(f);out.writerow(['id','stop','samples','last_s','wheel_mean_mm_at_2s','left_mm','right_mm','last_angle_deg','peak_abs_angle_deg','wheel_ref_at_2s_rad_s','last_vref_mm_s']);out.writerows(rows)
