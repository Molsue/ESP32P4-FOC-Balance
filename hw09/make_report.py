# Generate the group-7 report in a copy of the provided DOCX template.
from pathlib import Path
import math,sys,csv
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
import pypdfium2 as pdfium
from docx import Document
from docx.shared import Pt,Cm,RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT,WD_CELL_VERTICAL_ALIGNMENT
import os
root=Path(__file__).resolve().parent
os.chdir(root)
out=Path("output")
out.mkdir(exist_ok=True)
template=Path("source/template.docx")
for k,f in [('c','msyh.ttc'),('cb','msyhbd.ttc'),('e','arial.ttf'),('b','arialbd.ttf')]:
    pdfmetrics.registerFont(TTFont(k,'C:/Windows/Fonts/'+f,subfontIndex=0))
navy='17344F';blue='15579C';teal='006D68';red='B54329';gray='42596D'; pale='ECF4FC'
def chart():
    h=440
    c=Canvas(str(out/'figure1.pdf'),pagesize=(1140,h))
    def txt(x,y,s,size=19,col=navy,font='c'):
        c.setFont(font,size);c.setFillColor(HexColor('#'+col));c.drawCentredString(x,h-y-size*.34,s)
    def line(pts,col=navy,arrow=True):
        c.setLineWidth(2.7);c.setStrokeColor(HexColor('#'+col))
        for (x,y),(a,b) in zip(pts,pts[1:]):c.line(x,h-y,a,h-b)
        if arrow:
            u=math.atan2(b-y,a-x)
            p=c.beginPath();p.moveTo(a,h-b)
            for v in [u+.44,u-.44]:p.lineTo(a-13*math.cos(v),h-b+13*math.sin(v))
            p.close();c.setFillColor(HexColor('#'+col));c.drawPath(p,fill=1,stroke=0)
    def box(x,y,w,l1,l2,col=navy,fill='F2F6FA'):
        c.setFillColor(HexColor('#'+fill));c.setStrokeColor(HexColor('#'+col));c.setLineWidth(2)
        c.roundRect(x,h-y-38,w,76,9,fill=1)
        txt(x+w/2,y-14,l1,20,col,'cb');txt(x+w/2,y+15,l2,19,col,'e')
    def summ(x):
        c.setLineWidth(2.5);c.setStrokeColor(HexColor('#'+navy));c.circle(x,h-147,17)
        txt(x,147,'Σ',18,navy,'b')
    def dot(x,y):
        c.setFillColor(HexColor('#'+navy));c.circle(x,h-y,4,fill=1,stroke=0)
    for x in (134,422,699,828):summ(x)
    box(181,147,177,'速度 PI 与低通','Cᵥ(z)  L(z)'.replace('ᵥ','v'),blue,pale)
    box(477,147,163,'直立比例积分','A(z)',navy)
    box(881,147,205,'左右轮速闭环','W(z)',teal,'E8F6F3')
    line([(8,147),(117,147)],blue);txt(61,120,'r  (m/s)',20,blue,'b');txt(52,174,'正弦入口',18,blue,'cb')
    for x1,x2 in [(151,181),(358,405),(439,477),(640,682),(716,811),(845,881)]:line([(x1,147),(x2,147)])
    txt(105,132,'−',21);txt(151,120,'+',21);txt(392,131,'+',21);txt(402,177,'−',21)
    txt(669,130,'+',20);txt(678,174,'−',21);txt(798,130,'+',20);txt(849,120,'+',20)
    txt(381,112,'θ*',20,blue,'b');txt(766,126,'ω*',20,navy,'b')
    line([(828,72),(828,130)],red);txt(828,56,'双脉冲   dω (rad/s)',21,red,'cb')
    line([(984,185),(984,319),(920,319)],teal)
    line([(984,219),(1110,219),(1110,22),(134,22),(134,130)],blue)
    dot(984,219);txt(429,54,'编码器反馈    vf = Rf F(z) ω',20,blue,'cb')
    txt(1044,249,'平均轮速 ω',19,teal,'cb')
    box(710,319,210,'轮轴车速换算','R (ω − dθ/dt)',teal,'E8F6F3')
    box(470,319,162,'车身模型','B(s)',navy)
    box(104,319,230,'姿态估计与角速度','Hθ ≈ 1    /    dθ/dt',blue,pale)
    line([(710,319),(632,319)],teal);txt(671,297,'v',22,teal,'b')
    line([(470,319),(334,319)])
    txt(376,300,'θ',22,navy,'b')
    line([(149,281),(149,209),(422,209),(422,164)],blue);txt(223,232,'倾角反馈',18,blue,'cb')
    line([(295,281),(295,249),(699,249),(699,164)],blue);txt(526,232,'陀螺反馈    8.125 dθ/dt',18,blue,'cb')
    line([(391,319),(391,404),(815,404),(815,357)],teal);dot(391,319);txt(602,383,'车架转动修正',18,teal,'cb')
    c.showPage();c.save()
    pdf=pdfium.PdfDocument(str(out/'figure1.pdf'))
    pdf[0].render(scale=2).to_pil().save(out/'figure1.png')
chart()
doc=Document(template)
body=doc._element.body
for e in list(body):
    if not e.tag.endswith('sectPr'): body.remove(e)
for k,v in list(doc.part.rels.items()):
    if v.reltype.endswith('/image'):doc.part.drop_rel(k)
sec=doc.sections[0]
sec.left_margin=sec.right_margin=Cm(1.85);sec.top_margin=Cm(1.7);sec.bottom_margin=Cm(1.65)
sec.header_distance=Cm(.7);sec.footer_distance=Cm(.75)
W=17.3
def run(p,t,size=11,col=navy,b=False,font='宋体'):
    r=p.add_run(t);r.bold=b;r.font.name='Times New Roman';r.font.size=Pt(size)
    r.font.color.rgb=RGBColor.from_string(col);r._element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'),font)
    return r
def fmt(p,before=0,after=4,line=1.24,center=False):
    pf=p.paragraph_format;pf.space_before=Pt(before);pf.space_after=Pt(after);pf.line_spacing=line
    pf.widow_control=True
    p.alignment=1 if center else 0
    return p
def para(t,size=11,col=navy,b=False,before=0,after=4,center=False,font='宋体'):
    p=fmt(doc.add_paragraph(),before,after,center=center);run(p,t,size,col,b,font);return p
def section(t):
    p=para(t,13,blue,True,7,5,font='微软雅黑');p.paragraph_format.keep_with_next=True
def cap(t):para(t,9.5,gray,False,1,4,True)
def note(t):para(t,10,gray,False,4,4)
def page(t):
    p=para(t,17,navy,True,0,6,font='微软雅黑');p.paragraph_format.page_break_before=True
def table(headers,rows,widths):
    tab=doc.add_table(rows=0,cols=len(headers));tab.alignment=WD_TABLE_ALIGNMENT.CENTER;tab.autofit=False
    for c,w in zip(tab.columns,widths):c.width=Cm(w)
    for i,row in enumerate([headers]+rows):
        tr=tab.add_row()
        for j,(a,t) in enumerate(zip(tr.cells,row)):
            a.width=Cm(widths[j]);a.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            sh=OxmlElement('w:shd');sh.set(qn('w:fill'),navy if i==0 else ('EDF4FA' if i%2 else 'F6F9FB'));a._tc.get_or_add_tcPr().append(sh)
            p=fmt(a.paragraphs[0],3,3,1.15)
            run(p,t,10,'FFFFFF' if i==0 else (blue if j==0 else navy),i==0 or j==0,'微软雅黑' if i==0 else '宋体')
    return tab
def me(k):return OxmlElement('m:'+k)
def expr(node,parts):
    for part in parts:
        if isinstance(part,str):
            el=me('r');t=me('t');t.set(qn('xml:space'),'preserve');t.text=part;el.append(t);node.append(el)
        else:
            kind,a,b=part;el=me(kind)
            for key,items in zip({'f':['num','den'],'sSub':['e','sub'],'sSup':['e','sup']}[kind],[a,b]):
                q=me(key);expr(q,[items] if isinstance(items,str) else items);el.append(q)
            node.append(el)
def frac(a,b):return ('f',a,b)
def sub(a,b):return ('sSub',a,b)
def sq(a):return ('sSup',a,'2')
def eq(*parts):
    p=fmt(doc.add_paragraph(),2,5,1.04,True)
    el=me('oMath');expr(el,parts);p._p.append(el)
def image(path,width=W):
    p=fmt(doc.add_paragraph(),2,0,1,True);p.add_run().add_picture(str(path),width=Cm(width))
header=fmt(sec.header.paragraphs[0],0,0,1)
run(header,'控制算法实验     /     第七组',9,gray,True,'微软雅黑')
header.paragraph_format.tab_stops.add_tab_stop(Cm(W-.1),2)
run(header,'\t09     车身模型辨识',9,blue,True,'微软雅黑')

para('车身模型辨识实验作业',20,navy,True,0,2,True,'微软雅黑')
para('第七组    /    ESP32-P4 双轮平衡车    /    实测数据待补',11,teal,True,0,8,True,'微软雅黑')
para('实验目标为辨识实际轮轴车速增量到俯仰角增量的二阶传递函数。车辆全程保留速度 PI、直立 PID 和左右轮速 PI。两组试验使用相同的控制参数和固定机械零点。')
section('1　扰动注入与倾角周期回摆采集')
table(['试验用途','激励位置与单位','需保存的数据'],[
('正弦辨识','速度外环给定 r = vref，单位 m/s。双脉冲端置零。','各频点保存实际给定、轮速目标、左右轮速、俯仰角及角速度。'),
('独立验证','vref = 0，直立 PID 后、左右轮速环前叠加同向 dω，单位 rad/s。','保存实际注入值及叠加后的两轮目标，同步记录车速与倾角。')],[2.6,7.0,7.7])
para('正弦参考采用 r(t) = A sin(2πft)。在稳定直立、停车后，按批准的幅值与频点采集。倾倒、持续饱和或传感器异常时停止激励。辨识窗口排除启停过渡、削顶、增益增强和电流降额段。',before=6)
para('每个样本采用同一时间戳。车轮按前进方向统一符号，左轮取原始读数的负值，右轮取正值。使用固定零点，定义 θ = −pitch，dθ/dt = −rate。编码器测得相对车架的角速度。')
eq('ω = ',frac([sub('ω','L'),' + ',sub('ω','R')],'2'),'，     v = R (ω − ',frac('dθ','dt'),') = R (ω + rate)')
para('车身辨识采用滚动无滑移假设，R 取交接记录的实测半径 0.032 m。速度环内部使用暂定半径 0.03275 m 和滤波轮速。两者用途不同，实验前须复核带载轮径和转动补偿的符号。')
section('2　多频点联合拟合二阶模型')
para('至少取 4 个不同频点，每频点至少 3 次。每次截取至少两个完整稳态周期，对 r、v、θ 在同一窗口用常数、余弦和正弦做最小二乘拟合。若余弦和正弦系数为 a、b，则复幅值为 a − jb。')
eq(sub('H','i'),' = ',frac('Θᵢ / Rᵢ','Vᵢ / Rᵢ'),' = ',frac('Θᵢ','Vᵢ'),'，     ',sub('s','i'),' = j2π',sub('f','i'),'，     ',sub('G','b'),'(s) = ',frac('ks',[sq('s'),' + ',sub('d','1'),'s + ',sub('d','0')]))
para('其中 Rᵢ 表示实际参考的复幅值。将各次复方程的实部和虚部堆叠，联合求解实系数 k、d₁、d₀。频响残差按各次实测值与模型值之差计算。')
eq('k sᵢ − ',sub('d','1'),' sᵢ Hᵢ − ',sub('d','0'),' Hᵢ = ',sq('sᵢ'),' Hᵢ')
note('频率点与重复次数按实际有效窗口统计。每次以实测车速为输入，保留相位信息。若车速基波接近噪声水平，则该次幅相比不可靠，须重新采集。')
table(['待补项目','补入内容'],[('倾角周期回摆波形','按频点叠加各次实测 Δθ(t)，横轴为秒，纵轴为度。'),
('辨识频率与模型','频点、各次幅相、拟合误差及本组数值传递函数待实测。')],[4.5,12.8])
page('3　独立脉冲扰动试验验证')
section('3.1　完整控制链路传递函数')
image(out/'figure1.png')
cap('图 1　双轮平衡车闭环结构。蓝色为速度给定与反馈，红色为双脉冲入口，绿色为轮速与车速换算。')
para('按 V4 ASSIST6 实际小信号工作点建模，采样周期 T = 0.005 s。程序先用当前误差和上一拍积分量算输出，再更新积分。定义离散积分算子 J 和差分算子 D。')
eq('J(z) = ',frac('T','z − 1'),'，    D(z) = ',frac('1 − z⁻¹','T'),'，    ',sub('F','τ'),'(z) = ',frac('1','1 + τ D(z)'))
table(['环节','传递函数或运算','程序对应关系'],[
('速度外环','Cv = 0.39 + 0.16 J，L = F₀.₀₇₀','θ* = L Cv (vf − r)，机械零点固定。'),
('直立环','A = 225 + 20 J，Kd = 8.125','ω* = A(θ* − θ) − Kd dθ/dt，微分只作用于测量。'),
('左右轮速 PI','Cw = 0.016 + 0.020 J','两轮各自用目标减去滤波轮速，输出 q 轴调制比。'),
('编码器反馈','F = F₀.₀₂₅，vf = Rf F ω','Rf = 0.03275 m，角速度以 rad/s 计。'),
('电机与驱动','uq ≈ 12 q，Gm 为下式所示名义模型','额定 12 V 线性近似，保留电压到机械轮速的单位换算。'),
('姿态与车身','Hθ ≈ 1，B(s) = Gᵦ(s)','姿态取融合角，陀螺仪提供角速度。车身参数用本组实测拟合。')],[3.0,6.75,7.55])
eq(sub('G','m'),'(s) = ',frac(['6.96287 × ',('sSup','10','7')],[sq('s'),' + 7273.458s + 4.184979 × ',('sSup','10','6')]))
para('电机参数沿用第七组原 Simulink 模型。若以零阶保持离散化电压到角位移的通道，再逐拍差分得到轮速，则名义轮速闭环为')
eq(sub('P','ω'),' = D · ZOH { ',frac('Gₘ(s)','s'),' }，     ',sub('W','nom'),' = ',frac('12 Cw Pω','1 + 12 Cw Pω F'))
note('名义计算中，滤波后轮速通道的 −3 dB 带宽约 172.92 rad/s。该值尚未通过装车实测验证。图中 W 采用第 3 页的装车等效模型，避免将课堂参数当成本组实测值。')
page('3.2　双脉冲硬件验证与理论计算')
section('由实际输入建立两个闭环传递函数')
para('在零转向、左右轮对称的小信号条件下，以平均目标轮速到平均相对轮速的通道为 W。只用正弦试验的目标与实测轮速复幅值，按单位直流增益的一阶假设拟合时间常数 τω。保留各频点残差，若拟合不符须修订模型。')
eq('W(z) = ',frac('1 − a','z − a'),'，     a = exp(−T / τω)')
para('由 Θ = B V 和 V = R(Ω − sΘ) 消除车架转动项，得到平均相对轮速到车身角度的连续模型。对角度和角速度输出一起做零阶保持离散化，分别记为 X 和 Y。')
eq(sub('X','c'),'(s) = ',frac('R B(s)','1 + R s B(s)'),'，    [ X    Y ]ᵀ = ZOH { [ Xc    s Xc ]ᵀ }')
para('定义 U = R(1 − Y)，故 V = U Ω、Θ = X Ω。令速度给定为零时，速度反馈经外环生成倾角目标，直立环对倾角和角速度产生负反馈。设 K 为这两条路径之和。')
eq('K = A ( L Cv Rf F − X ) − Kd Y，      Ω = W ( K Ω + dω )')
eq(frac('V','dω'),' = ',frac('U W','1 − W K'),'，                    ',frac('Θ','dω'),' = ',frac('X W','1 − W K'))
section('实测与计算的对比方法')
para('保持三环参数不变，用批准的双脉冲幅值独立重复 4 次。每次单独留存原始数据。两轮叠加同一信号，按实际注入起点对齐，减去各自激励前的稳态均值。理论计算逐次使用记录到的输入，不能用理想矩形替换。')
para('在四次共同覆盖的时间段内，按 5 ms 网格零阶保持实际输入、线性插值实测输出。分别平均四次实测值和四次理论值，在同一时间轴叠图，并计算平均曲线之间的均方根误差。')
table(['图 2 待补内容','横轴与纵轴','误差统计'],[
('上图　倾角对比','时间 t / s，倾角增量 Δθ / °','实测与理论 RMSE 待填，单位 rad'),
('下图　车速对比','时间 t / s，车速增量 Δv / (m/s)','实测与理论 RMSE 待填，单位 m/s')],[4.3,6.4,6.6])
section('模型适用范围与结果状态')
para('小信号推导适用于轮速 PI 保持基础增益、指令未触及限幅的区间。普通平衡日志缺少真实扰动通道。只有在同一固件、固定参数和一致方向约定下取得的数据，才可用于独立验证。')
para('原模型在零给定下运行 3 s，保存 30 001 个时间点，状态始终为零。该结果只核对了原模型的运行条件。课堂车身系数与当前固件参数组合时，名义离散闭环存在单位圆外极点，不能据此预测本车响应。')
note('资料依据为第七组 CascadePIDControl_2208.slx、V4 ASSIST6 控制源码与本车交接记录。本轮数据尚待采集。记录时须保留原始轮速、实际注入及保护状态，不能用手推记录代替双脉冲。')
doc.core_properties.title='第七组 · 车身模型辨识实验作业'
doc.core_properties.author='第七组'
doc.core_properties.last_modified_by='第七组'
doc.save(out/'作业9-第七组-车身模型辨识（实验前稿）.docx')
