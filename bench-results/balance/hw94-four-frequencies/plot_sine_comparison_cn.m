function stats=plot_sine_comparison_cn(folder)
% Compare all measured runs using the same four-cycle analysis window.
% Usage: plot_sine_comparison_cn(pwd) in the folder containing runs.csv.
idx=readtable(fullfile(folder,'runs.csv'),'TextType','string');
idx=idx(idx.kind=="sine",:);
freq=unique(idx.freq_Hz);
assert(numel(freq)==4,'Expected four sine frequencies');
fig=figure('Visible','off','Color','white','Position',[60 60 1320 820]);
if isprop(fig,'Theme'),theme(fig,'light');end
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
palette=[.04 .37 .66;.83 .29 .09;.02 .50 .39;.53 .28 .69];
stats=table;axs=gobjects(4,1);peak=0;
for j=1:4
    f=freq(j); rows=idx(idx.freq_Hz==f,:);
    ax=nexttile(layout);axs(j)=ax;hold(ax,'on');
    for k=1:height(rows)
        x=readtable(fullfile(folder,rows.file(k)));
        t=x.t_s;start=2+2/f;finish=2+6/f;
        assert(all(diff(t)>0) && t(end)>=finish && ...
            abs(rows.start_s(k)-start)<1e-6 && abs(rows.end_s(k)-finish)<1e-6);
        keep=t>=start & t<finish;
        ref=1000*x.vref_mps(keep);theta=-rad2deg(x.pitch_rad(keep));
        angleRad=2*pi*f*(t(keep)-2);
        D=[ones(size(ref)) cos(angleRad) sin(angleRad)];
        co=D\[ref theta];z=co(2,:)-1i*co(3,:);
        residual=theta-D*co(:,2);
        sample=table(rows.file(k),f,height(x),nnz(keep),abs(z(1)),abs(z(2)),...
            rad2deg(angle(z(2)/z(1))),sqrt(mean(residual.^2)),...
            'VariableNames',{'file','Hz','samples','fit_samples','ref_amp_mm_s',...
            'theta_amp_deg','theta_vs_ref_deg','residual_rms_deg'});
        stats=[stats;sample]; %#ok<AGROW>
        y=theta-mean(theta);
        peak=max(peak,max(abs(y)));
        plot(ax,(t(keep)-start)*f,y,'Color',palette(1+mod(k-1,4),:),...
            'LineWidth',1.3,'DisplayName',sprintf('第 %d 次',k));
    end
    grid(ax,'on');box(ax,'off');xlim(ax,[0 4]);xticks(ax,0:4);
    set(ax,'FontSize',11,'Color','white','XColor',[.12 .20 .31],'YColor',[.12 .20 .31]);
    title(ax,sprintf('%.2f 赫兹    平均同频幅值 %.4f°',f,mean(stats.theta_amp_deg(stats.Hz==f))),...
        'Color',[.09 .18 .29]);
    ylabel(ax,'倾角相对窗口均值的变化（°）');
    xlabel(ax,'自分析窗口起点经过的周期数');
    legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
end
bound=ceil(peak*1.06*20)/20;
for j=1:4,ylim(axs(j),[-bound bound]);end
title(layout,'平衡车正弦实测  |  各频点最后四个周期的车身倾角',...
    'FontSize',17,'Color',[.09 .18 .29]);
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
drawnow
writetable(stats,fullfile(folder,'sine_components.csv'));
exportgraphics(fig,fullfile(folder,'sine_comparison_cn.png'),'Resolution',200);
exportgraphics(fig,fullfile(folder,'sine_comparison_cn.pdf'),'ContentType','vector');
end
