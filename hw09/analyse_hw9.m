function result=analyse_hw9(folder,dst)
% ANALYSE_HW9  Offline only. No serial I/O, no actuation.
% With no arguments use data/runs.csv. Only list real tests in that folder.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'source'))
if nargin==0, folder=fullfile(root,'data');dst=fullfile(root,'output');end
if ~isfile(fullfile(folder,'runs.csv'))
    error('Missing data/runs.csv. See README and data/runs_template.csv.')
end
if ~isfolder(dst),mkdir(dst);end
idx=readtable(fullfile(folder,'runs.csv'),'TextType','string');
assert(all(ismember(idx.kind,["sine","pulse"])) && numel(unique(lower(idx.file)))==height(idx),'Use one unique file per trial')
s=idx(idx.kind=="sine",:); p=idx(idx.kind=="pulse",:);
n=height(s); assert(n>=12,'Need at least 12 sine runs')
assert(isempty(p) || height(p)==4,'Leave the pulse section out until all four runs are available')
[~,cfg]=hw9_plant; T=cfg.T;
runs=cell(n,1); W=zeros(n,1); traces=cell(n,1);
for j=1:n
    x=window(folder,s(j,:),cfg);
    f=s.freq_Hz(j); t=x.t_s-x.t_s(1);
    assert(f>0 && f<.5/T && all(abs(x.domega_radps)<1e-8),'Wrong port or frequency')
    assert(t(end)*f>=2,'Select at least two complete steady cycles')
    runs{j}=[x.t_s,x.vref_mps,x.v,x.theta,ones(size(t))*f];
    % Same frequency, timestamps and window also give the effective wheel path.
    A=[ones(size(t)) cos(2*pi*f*t) sin(2*pi*f*t)];
    coef=A\[x.ref,x.w,x.vref_mps,x.v,x.theta]; ph=coef(2,:)-1i*coef(3,:);
    assert(all(abs(ph)>1e-9),'No measurable fundamental')
    W(j)=ph(2)/ph(1);
    traces{j}=x;
end
[body,points]=p4_identify(runs);
f=points.Hz; H=points.pitch_over_v; Hfit=points.fit;
% Independently fit the target-to-relative-wheel dynamics on sine data only.
% Unit DC gain is the wheel PI hypothesis. The measured H is always exported.
pole1=@(tau) exp(-T/tau);
model=@(tau) (1-pole1(tau))./(exp(1i*2*pi*f*T)-pole1(tau));
tau=fminbnd(@(a)sum(abs(W-model(a)).^2),1e-5,2,optimset('TolX',1e-10));
Wfit=model(tau);
[P,meta]=hw9_plant(body,tau); rho=max(abs(pole(P)));
result=struct('body',body,'tau',tau,'rho',rho,'P',P,'meta',meta,'points',points);
stats=table(s.file,f,real(H),imag(H),abs(H),angle(H)*180/pi,abs(H-Hfit),...
    real(W),imag(W),abs(W-Wfit),'VariableNames',{'file','Hz','Hre','Him','Hmag','phase_deg','body_error','Wre','Wim','wheel_error'});
writetable(stats,fullfile(dst,'frequency.csv'))
summary=table(body(1),body(2),body(3),tau,rho,norm(H-Hfit)/norm(H),norm(W-Wfit)/norm(W),...
    'VariableNames',{'k','d1','d0','tau_s','rho','rel_body_error','rel_wheel_error'});
writetable(summary,fullfile(dst,'fit.csv'))
disp(summary)
save(fullfile(dst,'sine_fit.mat'),'result','traces')
fig=figure('Visible','off','Color','w','Position',[50 50 1120 720]);
guard=onCleanup(@()close(fig));
freq=unique(f);tiledlayout(ceil(numel(freq)/2),2,'TileSpacing','compact');
for a=1:numel(freq)
    nexttile; hold on
    for j=find(f==freq(a))'
        x=traces{j};plot(x.t_s-x.t_s(1),rad2deg(x.theta-mean(x.theta)),'LineWidth',1)
    end
    title(sprintf('%.4g Hz  /  %d runs',freq(a),nnz(f==freq(a))))
    xlabel('t (s)');ylabel('\Delta\theta (deg)'); grid on
end
exportgraphics(fig,fullfile(dst,'sine.png'),'Resolution',200);
if tau<1.01e-5 || tau>1.99
    error('Wheel time constant reached fit bound. Inspect frequency.csv.')
end
if ~isstable(P)
    error('Closed-loop model unstable. Inspect signs, units, wheel fit and timing. No validation claim.')
end
if isempty(p),fprintf('Sine analysis complete. No independent pulse trials supplied.\n');return,end
% Validate using all four actual pulse inputs, aligned at the first onset.
% Record theta and v increments relative to each trial's own pre-event mean.
u=cell(1,4); t0=-Inf; t1=Inf;
for j=1:4
    x=window(folder,p(j,:),cfg);
    assert(max(abs(x.vref_mps))<1e-8,'vref must be zero in validation')
    d=x.domega_radps;
    assert(max(abs(x.wref_l_radps-x.wref_r_radps))<1e-5,'Check common-mode wheel targets')
    on=abs(d)>1e-8;
    start=find(on & [true;~on(1:end-1)]);
    % Also allow adjacent lobes of opposite polarity.
    flips=find(on(1:end-1) & on(2:end) & d(1:end-1).*d(2:end)<0)+1;
    assert(numel(start)+numel(flips)==2 && ~on(end),'Check the two actual pulses')
    k=find(on,1); assert(k>2,'Need pre-pulse baseline')
    t=x.t_s-x.t_s(k); base=1:k-1;
    z=[x.v,x.theta];z=z-mean(z(base,:),1);
    u{j}=[t d z];t0=max(t0,t(1));t1=min(t1,t(end));
end
tg=(ceil(t0/T):floor(t1/T))'*T;
assert(tg(1)<0 && tg(end)>0)
allruns=zeros(numel(tg),5,4);
for j=1:4
    a=u{j};assert(tg(end)>=max(a(abs(a(:,2))>1e-8,1))+T,'Window cuts off the pulses')
    % Ignore roundoff when the aligned time lands exactly on a held edge.
    d=interp1(round(a(:,1),10),a(:,2),round(tg,10),'previous');
    y=interp1(a(:,1),a(:,3:4),tg,'linear');
    yp=lsim(P(:,1),d,(0:numel(tg)-1)'*T);
    allruns(:,:,j)=[d y yp(:,1:2)];
    writematrix([tg allruns(:,:,j)],fullfile(dst,sprintf('trial_%d.csv',j)))
end
avg=mean(allruns,3);
result.rmse=sqrt(mean((avg(:,2:3)-avg(:,4:5)).^2,1));
result.avg=avg;result.time=tg;
writetable(array2table([tg avg],'VariableNames',{'time_s','domega','v_meas','theta_meas','v_calc','theta_calc'}),fullfile(dst,'average.csv'))
save(fullfile(dst,'validation.mat'),'result','allruns','u','p')
clf(fig);tiledlayout(2,1,'TileSpacing','compact')
for i=[3 2]
    nexttile
    if i==3, scale=180/pi;unit='\Delta\theta (deg)';else,scale=1;unit='\Delta v (m/s)';end
    plot(tg,scale*avg(:,i),'LineWidth',1.7);hold on
    plot(tg,scale*avg(:,i+2),'--','LineWidth',1.7);grid on
    ylabel(unit);xlabel('t (s)');legend('Measured, mean of 4','Predicted, mean of 4','Location','best')
end
exportgraphics(fig,fullfile(dst,'pulse.png'),'Resolution',200)
fprintf('Four-run mean RMSE: v %.6g m/s, theta %.6g rad\n',result.rmse)
end

function x=window(folder,row,cfg)
x=readtable(fullfile(folder,row.file));
names={'t_s','vref_mps','domega_radps','wref_l_radps','wref_r_radps','w_l_radps','w_r_radps','pitch_rad','rate_radps','valid'};
assert(all(ismember(names,x.Properties.VariableNames)),'Missing logged channels')
assert(all(isfinite(x.t_s)) && all(diff(x.t_s)>0),'Invalid timestamps')
x=x(x.t_s>=row.start_s & x.t_s<=row.end_s,:);
assert(height(x)>=4 && all(isfinite(x{:,names}),'all') && all(x.valid==1),'Window empty or invalid/limited samples')
assert(all(diff(x.t_s)<=.012) && abs(median(diff(x.t_s))-cfg.T)<.001,'Check time units/dropouts')
x.w=(x.w_l_radps+x.w_r_radps)/2;
x.ref=(x.wref_l_radps+x.wref_r_radps)/2;
x.theta=-x.pitch_rad; x.v=cfg.R*(x.w+x.rate_radps);
end
