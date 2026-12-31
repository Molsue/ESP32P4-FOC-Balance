% MATLAB, 1 Hz, second real repetition. No serial I/O.
d=readtable('sine_1000mHz_02.csv');
ix=d.t_s>=4 & d.t_s<8;
t=d.t_s(ix)-4;
D=[ones(size(t)) cos(2*pi*t) sin(2*pi*t)];
q=2*pi*32/4096;
v=16*(d.w_l_radps(ix)+d.w_r_radps(ix));
c=D\v;
a=hypot(c(2),c(3));
u=(0:799)'*.005; X=[ones(size(u)) cos(2*pi*u) sin(2*pi*u)];
n=round(-5*cos(2*pi*u)/(2*pi*q));
sim=(n-circshift(n,1))*q/.005;
b=X\sim;
fig=figure('Visible','off','Position',[30 30 1140 750],'Color','w');
if isprop(fig,'Theme'),theme(fig,'light');end
tl=tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
title(tl,'1 赫兹正弦试验  |  读数为零时，轮子也可能在缓慢转动','FontSize',17)
for i=1:3
 ax=nexttile;hold on
 if i==1
  stairs(u,sim,'Color',[.53 .75 .86],'LineWidth',1.1);
  plot(u,X*b,'Color',[.035 .32 .57],'LineWidth',2.2)
  title(sprintf('量化仿真  ·  假设单轮准确跟随给定，四周期拟合幅值 %.3f 毫米/秒',hypot(b(2),b(3))))
  legend('模拟单轮原始读数','同频拟合','Location','northeastoutside','Box','off');
 elseif i==2
  stairs(t,v,'Color',[.93 .65 .47],'LineWidth',1.1);
  plot(t,D*c,'Color',[.70 .21 .05],'LineWidth',2.2);
  title(sprintf('实车第 2 次  ·  双轮相对车身的平均轮速，四周期拟合幅值 %.3f 毫米/秒',a))
  legend('实测双轮平均值','同频拟合','Location','northeastoutside','Box','off');
 else
  y=32*d.rate_radps(ix)+v;
  h=D\y;
  plot(t,D(:,2:3)*c(2:3),'Color',[.7 .21 .05],'LineWidth',2.2);
  plot(t,D(:,2:3)*h(2:3),'Color',[.02 .46 .38],'LineWidth',2.2);
  title('实测同频分量放大  ·  已去掉均值，补偿方向仍需实物核验')
  legend('双轮平均值','补偿后车速估计','Location','northeastoutside','Box','off');
 end
 if i<3,ylim([-11.5 11.5]);yticks(-10:5:10);else,ylim([-.36 .36]);yticks(-.3:.15:.3);end
 xlim([0 2]);xticks(0:.25:2); grid on;ylabel('速度（毫米/秒）');
 set(ax,'FontSize',11,'XColor',[.1 .18 .28],'YColor',[.1 .18 .28]);
end
xlabel('从分析窗口起点计时（秒）    图中展示前两个周期，拟合使用全部四个周期')
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
drawnow;exportgraphics(fig,'compare_1Hz_cn.png','Resolution',170);close(fig)