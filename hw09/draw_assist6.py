from pathlib import Path
from hashlib import sha256
import re,math
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
import pypdfium2 as pdfium
w=Path(__file__).resolve().parents[1]
root=w/'hw09/ASSIST6/figures'
src=w/'bench-results/balance/v4-assist6-20261229-170450-COM3'
for ln in (src/'build-manifest.txt').read_text().splitlines()[1:]:
    sha,n=ln.split('  ',1)
    assert sha256(((src if n.startswith('build/') else w)/n).read_bytes()).hexdigest()==sha
assert '936949a47876' in (src/'program-20261229-170450.log').read_text()
cfg=dict(re.findall(r'^#define\s+(\w+)\s+([.0-9]+)f',(src/'cascade-config-used.h').read_text(),re.M))
for k,x in dict(WHEEL_RADIUS_M=.03275,SPEED_KP=.39,SPEED_KI=.16,PITCH_FILTER_S=.07,UPRIGHT_KP=225,UPRIGHT_KI=20,UPRIGHT_KD=8.125,WHEEL_KP=.016,WHEEL_KI=.02,WHEEL_REF_LIMIT=6).items():assert float(cfg[k])==x
colors={'ink':'152F48','mid':'425D74','blue':'105998','dark':'123952','pale':'F0F6FC','red':'AC3B1A','warm':'FFF3EB','teal':'006E64','mint':'EDF8F5','white':'FFFFFF','grey':'EFF3F7','gold':'924B0C','muted':'C5D6DF'}
for k,v in list(colors.items()):colors[k]=HexColor('#'+v)
cm={}
for k,f in [('n','msyh.ttc'),('b','msyhbd.ttc'),('m','cambria.ttc'),('s','arial.ttf'),('bold','arialbd.ttf')]:
    fp='C:/Windows/Fonts/'+f
    fm.registerFont(TTFont(k,fp,subfontIndex=0))
    cm[k]=fm.getFont(k).face.charToGlyph
def new(name,W0,H0,title):
    global file,W,H,c
    W,H=W0,H0
    file=root/name
    c=Canvas(str(file.with_suffix('.pdf')),pagesize=(W,H))
    c.setTitle(title);c.setAuthor('第七组');c.setLineJoin(1);c.setLineCap(1)
def done(scale):
    c.showPage();c.save()
    pdf=pdfium.PdfDocument(str(file.with_suffix('.pdf')))
    pdf[0].render(scale=scale).to_pil().save(file.with_suffix('.png'),dpi=(300,300))
def txt(x,y,t,size=21,col='ink',font='n',align='c',width=None):
    parts=[]
    for a in re.split(r'([_^]\{[^}]+\})',t):
        sub=a.startswith('_{');sup=a.startswith('^{')
        if not a: continue
        if sub or sup:a=a[2:-1]
        h=size*(.72 if sub or sup else 1)
        for ch in a:
            f=font if ord(ch) in cm[font] else ('m' if ord(ch) in cm['m'] else 'n')
            assert ord(ch) in cm[f],ch
            parts.append((ch,f,h,(-.23 if sub else .42 if sup else 0)*size,fm.stringWidth(ch,f,h)))
    ww=sum(a[-1] for a in parts)
    if width and ww>width+.01:print('overwidth',round(ww),width,t)
    x-=ww*(.5 if align=='c' else 1 if align=='r' else 0)
    c.setFillColor(colors[col])
    for a,f,h,d,dx in parts:
        c.setFont(f,h);c.drawString(x,H-y-.33*size+d,a);x+=dx
def rect(x,y,w,h,edge='muted',fill='white',r=12,dash=False):
    c.saveState();c.setStrokeColor(colors[edge]);c.setFillColor(colors[fill]);c.setLineWidth(2)
    if dash:c.setDash(8,6)
    c.roundRect(x,H-y-h,w,h,r,stroke=1,fill=1);c.restoreState()
def box(x,y,w,h,t,lines,col='ink',fill='white',dash=False):
    rect(x,y-h/2,w,h,col,fill,12,dash)
    txt(x+w/2,y-h/2+26,t,22,col,'b',width=w-12)
    for i,item in enumerate(lines):
        a,sz,f=(item if type(item)==tuple else (item,23,'m'))
        txt(x+w/2,y-h/2+26+(i+1)*(h-49)/len(lines),a,sz,col,f,width=w-12)
def wire(pts,col='ink',arr=True,dash=False,bridge=False):
    c.saveState()
    for cut in ([True,False] if bridge else [False]):
        c.setLineWidth(10 if cut else 3)
        c.setStrokeColor(colors['white' if cut else col])
        if dash:c.setDash(8,6)
        for (a,b),(x,y) in zip(pts,pts[1:]):c.line(a,H-b,x,H-y)
    if arr:
        u=math.atan2(y-b,x-a)
        path=c.beginPath();path.moveTo(x,H-y)
        for v in [u+.45,u-.45]:path.lineTo(x-14*math.cos(v),H-y+14*math.sin(v))
        path.close();c.setFillColor(colors[col]);c.drawPath(path,fill=1,stroke=0)
    c.restoreState()
def dot(x,y,col='ink'):
    c.setFillColor(colors[col]);c.circle(x,H-y,5,fill=1,stroke=0)
def summ(x,y,l,b=None,u=None):
    c.setStrokeColor(colors['ink']);c.setLineWidth(2.3);c.circle(x,H-y,20)
    txt(x,y,'Σ',22,'ink','bold');txt(x-33,y-19,l,24,'ink','bold')
    if b:txt(x-17,y+34,b,24,'ink','bold')
    if u:txt(x-17,y-34,u,24,'red','bold')
def header(title,lab):
    txt(40,42,title,31,'ink','b','l')
    txt(W-38,43,lab,19,'mid','b','r')
    wire([(40,76),(W-40,76)],'muted',False)
new('3-1_ASSIST6',1710,1136,'图 1 · V4 ASSIST6 三环控制与传递函数')
header('图 1     三环控制与各链路传递函数','第七组    /    ESP32-P4    /    V4 ASSIST6    /    200 Hz')
txt(40,113,'小信号模型    ·    零转向，基础增益，未限幅，未降额',20,'mid','b','l')
txt(1668,113,'虚线为作业试验端口，当前板上固件未加载激励',19,'red','b','r')
y=236
box(38,y,183,104,'正弦给定',['r = v_{ref}   (m/s)'],'blue','pale',True)
wire([(221,y),(260,y)],'blue',True,True)
summ(280,y,'−','+')
wire([(300,y),(350,y)])
box(350,y,285,144,'速度 PI 与目标低通',['C_{v} = 0.39 + 0.16 J','L = 1 / (1 + 0.070 D)','θ* = L C_{v} (v_{f} − r)'],'blue','pale')
wire([(635,y),(693,y)]);txt(661,259,'θ*',22,'blue','m')
summ(713,y,'+','−')
wire([(733,y),(790,y)])
box(790,y,304,144,'直立 PID  ·  测量微分',['A = 225 + 20 J','e = θ* − θ','ω* = A e − 8.125 γ'],'ink','grey')
wire([(1094,y),(1160,y)]);txt(1122,260,'ω*',22,'ink','m')
summ(1180,y,'+',None,'+')
txt(1180,148,'双脉冲  dω  (rad/s)',21,'red','b');wire([(1180,166),(1180,216)],'red',True,True)
wire([(1200,y),(1262,y)])
box(1262,y,366,120,'同向分配与限幅',['u_{L} = u_{R} = sat_{±6} (ω* + dω)',('零转向，单位 rad/s',18,'n')],'teal','mint')
wire([(1445,296),(1445,320),(1563,320),(1563,582)],'teal',False)
for j,cy in enumerate([441,582]):
    i='LR'[j]
    wire([(1563,cy),(1492,cy)],'teal');txt(1527,cy-20,'u_{'+i+'}',22,'teal','m')
    box(843,cy,649,120,('左轮' if not j else '右轮')+'速度闭环    W_{'+i+'}(z)    [1, 2]',[
        'C_{w} = 0.016 + 0.020 J        W_{'+i+'} = C_{w} P_{'+i+'} / (1 + C_{w} P_{'+i+'} F)',
        ('P_{'+i+'} 为 q 轴调制比到该轮相对轮速的装车通道，待测',18,'n')],'teal','mint')
    wire([(843,cy),(800,cy),(800,cy+(-1 if j else 1)*43),(766,cy+(-1 if j else 1)*43)],'teal')
    txt(801,cy+(23 if j else -21),'ω_{'+i+'}',21,'teal','m')
dot(1563,441,'teal')
box(518,511,248,135,'编码器方向统一',['ω_{L} = −w_{1}     ω_{R} = w_{2}','ω = (ω_{L} + ω_{R}) / 2'],'teal','mint')
wire([(518,511),(414,511)],'teal')
box(122,511,292,160,'车速反馈   [1, 2]',['F = 1 / (1 + 0.025 D)','v_{f} = R_{f} F ω','R_{f} = 0.03275 m'],'blue','pale')
wire([(280,431),(280,256)],'blue')
txt(303,378,'v_{f}',23,'blue','m','l')
wire([(466,511),(466,631),(216,631),(216,691)],'teal')
dot(466,511,'teal');txt(488,549,'ω',22,'teal','m')
box(40,766,352,150,'轮轴车速   [3]',['v ≈ R_{eff} (ω − γ)',('带载半径与补偿方向待核实',19,'n'),('前提为轮胎无明显滑移',18,'n')],'teal','mint')
wire([(392,766),(496,766)],'teal');txt(444,740,'Δv',24,'teal','m')
box(496,766,387,150,'车身二阶模型   [3]',['G_{b}(s) = Δθ / Δv','G_{b}(s) = ks / (s^{2} + d_{1}s + d_{0})',('k、d₁、d₀ 待本车正弦辨识',19,'n')],'gold','warm')
wire([(883,766),(1000,766)]);txt(941,742,'姿态',18,'ink','b')
box(1000,766,568,150,'IMU 互补滤波   [2]',['H = 1 / (1 + 0.65 D)       θ = H (θ_{acc} + 0.65 γ)','θ = −pitch          γ = −rate',('重力修正有效、未削顶时成立，角度用 rad',18,'n')],'blue','pale')
wire([(1568,766),(1664,766),(1664,346),(713,346),(713,256)],'blue',True,False,True)
wire([(942,346),(942,308)],'blue');dot(942,346,'blue')
txt(825,327,'θ  反馈',18,'blue','b')
txt(1382,366,'倾角 θ 与角速度 γ 分别反馈',18,'blue','b')
txt(969,326,'γ',23,'blue','m')
wire([(1284,841),(1284,884),(216,884),(216,841)],'teal')
txt(756,864,'γ    车架转动补偿，仅用于辨识车速换算',19,'teal','b')
rect(38,912,1634,87,'muted','grey',9)
txt(62,938,'离散算子',21,'ink','b','l')
txt(215,938,'T = 0.005 s           J(z) = T / (z − 1)           D(z) = (1 − z^{−1}) / T           w_{i} = D(z) φ_{i}',23,'ink','m','l')
txt(62,973,'φ 为编码器展开后的机械角。图中按名义周期线性化，固件使用实测时间间隔。轮速闭环的 P 包括电压型 FOC、轮载动力学与编码器测速。',18,'mid','n','l')
txt(40,1032,'[1]  firmware/balance/main/cascade_config.h  第 5–24 行    /    firmware/balance-offline/main/main.c  第 17、188–195 行',18,'mid','n','l')
txt(40,1068,'[2]  firmware/balance/main/control.c  第 70–117、120–166 行    /    firmware/components/p4_devices/wheel_math.c  第 4–28 行',18,'mid','n','l')
txt(40,1104,'[3]  作业 9 第 1、2、3.2 节。参考固件为 2026-12-29 17:04 回读版，应用 SHA-256 前 12 位为 936949a47876。',18,'mid','n','l')
done(2)
new('1_sine_port',1420,540,'第 1 节 · 正弦扰动位置')
header('正弦扰动注入位置','第七组   /   V4 ASSIST6   /   正弦辨识接线图')
box(36,207,253,116,'正弦替代零速给定',['r = A sin(2πft)   (m/s)'],'blue','pale',True)
wire([(289,207),(336,207)],'blue',True,True);summ(356,207,'−','+')
wire([(376,207),(426,207)])
box(426,207,208,116,'速度 PI 与低通',['θ* = L C_{v} (v_{f} − r)'],'blue','pale')
wire([(634,207),(686,207)])
box(686,207,195,116,'直立 PID',['ω*   (rad/s)'])
wire([(881,207),(937,207)])
box(937,207,207,116,'双轮轮速闭环',['dω = 0'],'teal','mint')
wire([(1144,207),(1190,207)])
box(1190,207,191,116,'电机与车身',['v ,  θ'],'teal','mint')
wire([(1240,265),(1240,326),(783,326),(783,265)],'blue')
txt(1015,303,'姿态反馈    θ、γ',20,'blue','b')
wire([(1334,265),(1334,396),(356,396),(356,227)],'teal')
txt(700,370,'编码器车速反馈    v_{f}',20,'teal','b')
txt(40,451,'同步采集实际给定 r、两轮目标与原始轮速、倾角 θ 和角速度 γ。图示为试验注入位置，另须提交倾角实测回摆波形。',20,'ink','n','l')
txt(40,498,'依据   作业 9 第 1 节  /  control.c 第 52–60、70–117 行  /  V4 ASSIST6 的速度给定当前为零，试验激励尚未接入。',18,'mid','n','l')
done(2)
