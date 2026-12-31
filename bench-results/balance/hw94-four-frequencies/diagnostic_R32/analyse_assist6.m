function result=analyse_assist6(R,folder,dst)
% ANALYSE_ASSIST6  Offline only. No serial I/O, no actuation.
% R must be the verified loaded radius (m). Only actual data may be supplied.
root=fileparts(mfilename('fullpath'));
assert(nargin>=1,'Provide verified loaded wheel radius R in metres.')
if nargin<2, folder=fullfile(root,'data');end
if nargin<3, dst=fullfile(root,'results',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));end
if ~isfile(fullfile(folder,'runs.csv'))
    error('Missing data/runs.csv. See README and data/runs_template.csv.')
end
assert(~isfolder(dst) || isempty(dir(fullfile(dst,'*.csv'))),'Use a fresh output directory')
if ~isfolder(dst),mkdir(dst);end
idx=readtable(fullfile(folder,'runs.csv'),'TextType','string');
assert(all(ismember(idx.kind,["sine","pulse"])) && numel(unique(lower(idx.file)))==height(idx),'Use one unique file per trial')
s=idx(idx.kind=="sine",:); p=idx(idx.kind=="pulse",:);
n=height(s); assert(n>=12,'Need at least 12 sine runs')
assert(isempty(p) || height(p)==4,'Leave the pulse section out until all four runs are available')
[~,cfg]=assist6_model([],[],R); T=cfg.T;
runs=cell(n,1); W=zeros(n,2); traces=cell(n,1);
for j=1:n
    x=window(folder,s(j,:),cfg);
    f=s.freq_Hz(j); t=x.t_s-x.t_s(1);
    assert(f>0 && f<.5/T && all(abs(x.domega_radps)<1e-8),'Wrong port or frequency')
    assert(t(end)*f>=2,'Select at least two complete steady cycles')
    runs{j}=[x.t_s,x.vref_mps,x.v,x.theta,ones(size(t))*f];
    % Same frequency, timestamps and window also give the effective wheel path.
    A=[ones(size(t)) cos(2*pi*f*t) sin(2*pi*f*t)];
    coef=A\[x.wref_l_radps,x.wref_r_radps,x.w_l_radps,x.w_r_radps,x.vref_mps,x.v,x.theta]; ph=coef(2,:)-1i*coef(3,:);
    assert(all(abs(ph)>1e-9),'No measurable fundamental')
    W(j,:)=ph(3:4)./ph(1:2);
    traces{j}=x;
end
[body,points]=p4_identify(runs);
f=points.Hz; H=points.pitch_over_v; Hfit=points.fit;
% Independently fit the target-to-relative-wheel dynamics on sine data only.
% Unit DC gain is the wheel PI hypothesis. The measured H is always exported.
pole1=@(tau) exp(-T/tau);
model=@(tau) (1-pole1(tau))./(exp(1i*2*pi*f*T)-pole1(tau));
tau=zeros(1,2); Wfit=zeros(n,2);
for i=1:2
    tau(i)=fminbnd(@(a)sum(abs(W(:,i)-model(a)).^2),1e-5,2,optimset('TolX',1e-10));
    Wfit(:,i)=model(tau(i));
end
[P,meta]=assist6_model(body,tau,R); rho=max(abs(pole(P)));
result=struct('body',body,'tau',tau,'rho',rho,'P',P,'meta',meta,'points',points,'dst',dst);
stats=table(s.file,f,real(H),imag(H),abs(H),angle(H)*180/pi,abs(H-Hfit),...
    real(W(:,1)),imag(W(:,1)),abs(W(:,1)-Wfit(:,1)),real(W(:,2)),imag(W(:,2)),abs(W(:,2)-Wfit(:,2)),...
    'VariableNames',{'file','Hz','Hre','Him','Hmag','phase_deg','body_error','WLre','WLim','WL_error','WRre','WRim','WR_error'});
writetable(stats,fullfile(dst,'frequency.csv'))
summary=table(R,body(1),body(2),body(3),tau(1),tau(2),rho,norm(H-Hfit)/norm(H),norm(W-Wfit,'fro')/norm(W,'fro'),...
    'VariableNames',{'R_m','k','d1','d0','tau_L_s','tau_R_s','rho','rel_body_error','rel_wheel_error'});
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
if any(tau<1.01e-5 | tau>1.99)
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
    if j==1, refAmplitude=max(abs(d));end
    assert(abs(max(abs(d))-refAmplitude)<1e-6,'Pulse amplitudes differ. Review input.')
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
exportgraphics(fig,fullfile(dst,'pulse.png'),'Resolution',300)
exportgraphics(fig,fullfile(dst,'pulse.pdf'),'ContentType','vector')
fprintf('Four-run mean RMSE: v %.6g m/s, theta %.6g rad\n',result.rmse)
end

function x=window(folder,row,cfg)
x=readtable(fullfile(folder,row.file));
names={'t_s','vref_mps','domega_radps','wref_l_radps','wref_r_radps','w_l_radps','w_r_radps','pitch_rad','rate_radps'};
assert(all(ismember(names,x.Properties.VariableNames)),'Missing logged channels')
assert(all(isfinite([row.start_s row.end_s])) && row.end_s>row.start_s,'Invalid window')
assert(all(isfinite(x.t_s)) && all(diff(x.t_s)>0),'Invalid timestamps')
x=x(x.t_s>=row.start_s & x.t_s<=row.end_s,:);
assert(height(x)>=4 && all(isfinite(x{:,names}),'all'),'Window empty or nonfinite')
x.w=(x.w_l_radps+x.w_r_radps)/2;
assert(max(abs(x.wref_l_radps-x.wref_r_radps))<1e-5,'Not common mode')
x.theta=-x.pitch_rad; x.v=cfg.R*(x.w+x.rate_radps);
end
