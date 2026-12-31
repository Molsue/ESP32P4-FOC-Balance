function stats=plot_frequency_cn(folder, sessions)
% Plot exported raw samples, including incomplete starts. No wheel radius needed.
if nargin<2
    folders=dir(fullfile(folder,'hw9_*'));
    sessions={folders([folders.isdir]).name};
end
files=sort(cellfun(@(s) fullfile(folder,s),sessions,'UniformOutput',false));
assert(~isempty(files),'No exported trace');
stats=table;
fig=figure('Visible','off','Color','white','Position',[60 60 1440 max(440,265*numel(files)+100)]);
if isprop(fig,'Theme'),theme(fig,'light');end
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(numel(files),3,'TileSpacing','compact','Padding','compact');
col=[0.07 0.38 0.61];orange=[0.83 0.29 0.09];
for k=1:numel(files)
    src=files{k};
    [~,label]=fileparts(src);
    meta=readtable(fullfile(src,'metadata.csv'),'TextType','string');
    x=readtable(fullfile(src,'trial.csv'));
    f=meta.freq_Hz(1);t=x.t_s;ref=1000*x.vref_mps;theta=-rad2deg(x.pitch_rad);
    assert(f>0 && meta.kind(1)=="sine")
    if k==1, freq=f; end
    assert(f==freq,'Select sessions with the same frequency');
    switch meta.status(1)
        case "complete", state='采集完成';
        case "excitation_cut", state='激励中断';
        otherwise, state='未完整采集';
    end
    id=regexp(label,'^hw9_([0-9]+)_','tokens','once');
    start=2+2/f;finish=2+6/f;
    a=nexttile; plot(t,ref,'Color',col,'LineWidth',1.4);
    ylabel('给定速度（毫米/秒）');grid on;box off
    title(sprintf('记录 %s  ·  %.2f 赫兹  ·  %.3f 秒  ·  %s',id{1},f,t(end),state),'Interpreter','none')
    b=nexttile;plot(t,theta,'Color',orange,'LineWidth',1);
    title('车身实测倾角（全程）');ylabel('车身倾角（°）');grid on;box off
    c=nexttile;
    during=t>=2 & t<=finish;
    plot(c,t(during),theta(during),'Color',orange,'LineWidth',1.1);
    grid on;box off;title('正弦激励期间的车身倾角')
    xlabel('采集时间（秒）');ylabel('车身倾角（°）')
    if any(during),xlim(c,[2 finish]);end
    for ax=[a,b,c]
        set(ax,'Color','white','XColor',[.12 .20 .31],'YColor',[.12 .20 .31]);
        ax.Title.Color=[.10 .19 .30];
        ax.XLabel.Color=[.12 .20 .31];ax.YLabel.Color=[.12 .20 .31];
    end
    for ax=[a,b]
        xlim(ax,[0 max(.1,t(end))]);xlabel(ax,'采集时间（秒）');
        for edge=[2 finish]
            if edge<t(end),xline(ax,edge,'--','Color',[.45 .49 .53]);end
        end
    end
    % Report a sinusoidal component only if the scheduled four cycles were driven.
    amp=NaN;resid=NaN;refamp=NaN;phase=NaN;
    ix=t>=start & t<finish;
    if t(end)>=finish && meta.status(1)~="excitation_cut" && nnz(ix)>3 && any(ref(ix))
        ph=2*pi*f*t(ix);
        D=[ones(size(ph)) cos(ph) sin(ph)];
        coef=D\[ref(ix) theta(ix)];
        z=coef(2,:)-1i*coef(3,:);
        refamp=abs(z(1));amp=abs(z(2));phase=rad2deg(angle(z(2)/z(1)));
        resid=sqrt(mean((theta(ix)-D*coef(:,2)).^2));
    end
    row=table(string(label),f,height(x),t(end),meta.status(1),meta.stop(1),refamp,amp,resid,phase,...
        'VariableNames',{'session','Hz','samples','last_s','status','stop','ref_amp_mm_s','theta_amp_deg','theta_residual_rms_deg','theta_vs_ref_deg'});
    stats=[stats;row]; %#ok<AGROW>
end
title(layout,sprintf('平衡车正弦激励实测  ·  %.2f 赫兹  |  虚线标记激励的起止时刻',freq),...
    'Color',[.1 .19 .30],'FontSize',17,'FontWeight','bold')
set(findall(fig,'Type','axes'),'FontSize',11)
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei')
drawnow
stem=sprintf('sine_%03dHz_cn',round(100*freq));
writetable(stats,fullfile(folder,'frequency_summary_cn.csv'))
exportgraphics(fig,fullfile(folder,[stem '.png']),'Resolution',200)
exportgraphics(fig,fullfile(folder,[stem '.pdf']),'ContentType','vector')
disp(stats)
end
