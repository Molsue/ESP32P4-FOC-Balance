function qa_assist6
% Arithmetic regression test only. No file from here is an experiment.
root=fileparts(mfilename('fullpath'));
tmp=tempname;mkdir(tmp);clean=onCleanup(@()rmdir(tmp,'s'));
params=[8 4 -50];tau=.03;
[~,c]=assist6_model; [P,cfg]=assist6_model(params,[tau tau],c.Rf);T=cfg.T; R=cfg.R;
assert(isstable(P)); Q=assist6_model(params,[tau tau*1.1],c.Rf);assert(isstable(Q))
t=(0:T:10)';idx=cell(16,5);k=0;
for f=[.4 .7 1.1 1.6]
    s=2i*pi*f; z=exp(s*T); B=8*s/(s^2+4*s-50);
    W=(1-exp(-T/tau))/(z-exp(-T/tau));
    % Independently check the assembled discrete closed loop at this frequency.
    X=evalfr(cfg.Xz,z); J=T/(z-1); D=(1-1/z)/T;
    Av=cfg.Rf*(.39+.16*J)/(1+.070*D)/(1+.025*D);
    C=225+20*J; E=W/(1-W*(C*(Av-X(1))-8.125*X(2)));
    H=evalfr(P,z);
    assert(norm(H(1:2,1)-E*[R*(1-X(2));X(1)])<1e-7)
    for j=1:3
        k=k+1;name=sprintf('synthetic_%02d.csv',k);
        a=exp(s*t+.2i*j);vr=.01*a;wref=3*vr;
        w=W*wref;v=R*w./(1+R*s*B);th=B*v;
        dump(tmp,name,t,real(vr),zeros(size(t)),real(wref),real(w),-real(th),-real(s*th))
        idx(k,:)={'sine',name,f,0,10};
    end
end
t=(0:T:2)';
for j=1:4
    d=zeros(size(t));d(51:62)=.04;d(85:96)=.04;
    y=lsim(P(:,1),d,t); name=sprintf('synthetic_p%d.csv',j);
    dump(tmp,name,t,0*t,d,y(:,4),y(:,1)/R,-y(:,2),0*t)
    idx(12+j,:)={'pulse',name,0,0,2};
end
writecell([{'kind','file','freq_Hz','start_s','end_s'};idx],fullfile(tmp,'runs.csv'))
q=analyse_assist6(R,tmp,fullfile(tmp,'test_only'));
assert(norm(q.body-params)<1e-5 && all(abs(q.tau-tau)<1e-6))
assert(max(q.rmse)<1e-6)
assert(isfile(fullfile(tmp,'test_only','pulse.png')) && isfile(fullfile(tmp,'test_only','sine.png')))
fprintf('PASS: synthetic fixtures only. No vehicle measurements. Temporary files discarded.\n')
end
function dump(path,name,t,r,d,wr,w,p,g)
a=array2table([t r d wr wr w w p g ones(size(t))],'VariableNames',...
    {'t_s','vref_mps','domega_radps','wref_l_radps','wref_r_radps','w_l_radps','w_r_radps','pitch_rad','rate_radps','valid'});
writetable(a,fullfile(path,name))
end
