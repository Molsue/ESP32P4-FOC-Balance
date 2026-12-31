function stats=plot_center_cn(folder)
% HW9.4 stroke records. Use vehicle owner's radius for analysis only.
radius_mm=31.2;
dirs=dir(fullfile(folder,'hw9_*')); dirs=dirs([dirs.isdir]);
assert(~isempty(dirs),'No records');
fig=figure('Visible','off','Color','w','Position',[50 50 1350 max(460,340*numel(dirs)+110)]);
if isprop(fig,'Theme'),theme(fig,'light');end
cleanup=onCleanup(@()close(fig));
tl=tiledlayout(numel(dirs),2,'Padding','compact','TileSpacing','compact');
stats=table;
for i=1:numel(dirs)
    run=dirs(i).name;
    meta=readtable(fullfile(folder,run,'metadata.csv'),'TextType','string');
    assert(meta.kind(1)=="stroke" && meta.freq_Hz(1)==.5);
    d=readtable(fullfile(folder,run,'trial.csv'));
    t=d.t_s; dt=diff(t); assert(all(dt>0));
    [~,base]=min(abs(t-2));
    target=1000*d.vref_mps;
    % Logged references apply to the next interval, raw speeds to the previous one.
    xref=[0;cumsum(dt.*target(1:end-1))];
    w=(d.w_l_radps+d.w_r_radps)/2;
    theta=-d.pitch_rad;
    x=radius_mm*([0;cumsum(dt.*w(2:end))]-theta);
    x=x-x(base);
    v=radius_mm*(w+d.rate_radps);
    ix=t>=7 & t<15;
    amps=nan(1,4);
    if t(end)>=15 && meta.status(1)=="complete"
        D=[ones(nnz(ix),1) cos(pi*t(ix)) sin(pi*t(ix))];
        Y=[target v rad2deg(theta) x];
        c=D\Y(ix,:); amps=hypot(c(2,:),c(3,:));
    end
    row=table(string(run),height(d),t(end),meta.status(1),max(abs(xref)),amps(1),...
        amps(2),amps(2)/pi,amps(3),amps(4),...
        'VariableNames',{'session','samples','last_s','status','peak_ref_mm',...
        'ref_mm_s','estimated_mm_s','from_velocity_mm','theta_deg','from_position_mm'});
    stats=[stats;row]; %#ok<AGROW>
    a=nexttile;hold on;
    plot(t,xref,'Color',[.08 .40 .65],'LineWidth',1.8);
    plot(t,x,'Color',[.85 .33 .08],'LineWidth',1.3);
    ylabel('相对位移（毫米）');
    title(sprintf('记录 %s  |  给定积分峰值 %.2f 毫米',run(5:6),max(abs(xref))));
    legend('速度给定积分','编码器与倾角换算估计','Location','northoutside','Orientation','horizontal','Box','off')
    b=nexttile;plot(t,rad2deg(theta),'Color',[.02 .45 .39],'LineWidth',1.2);
    title('实测车身倾角');ylabel('倾角（°）');
    for ax=[a b]
        grid(ax,'on');xlim(ax,[0 max(t(end),.1)]);xlabel(ax,'接管时间（秒）');
        for edge=[3 15]
            if edge<t(end),xline(ax,edge,'--','HandleVisibility','off');end
        end
        set(ax,'FontSize',11,'XColor',[.12 .20 .31],'YColor',[.12 .20 .31]);
    end
end
title(tl,'0.50 赫兹居中往复试验  |  虚线标记六周期激励区间','FontSize',17);
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
drawnow
writetable(stats,fullfile(folder,'center_summary.csv'));
exportgraphics(fig,fullfile(folder,'center_cn.png'),'Resolution',180)
exportgraphics(fig,fullfile(folder,'center_cn.pdf'),'ContentType','vector')
disp(stats)
end
