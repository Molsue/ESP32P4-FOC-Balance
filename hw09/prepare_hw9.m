function prepare_hw9
% Read-only use of the supplied SLX. The unmodified model is a classroom baseline.
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'source'));
dst=fullfile(root,'checks'); if ~isfolder(dst),mkdir(dst);end
[~,m]=hw9_plant;
fprintf('MATLAB %s\n',version); fprintf('Open DC %.9f rad/s/V\n',dcgain(m.G));
for w={m.W,m.Wfilter}
    H=w{1}; fprintf('DC=%.8f bandwidth=%.6f rad/s rho=%.9f\n',dcgain(H),bandwidth(H),max(abs(pole(H))))
end
[num,den]=tfdata(m.W,'v');
writematrix([num;den],fullfile(dst,'wheel_z.csv'));
model='CascadePIDControl_2208';
load_system(model); cleanup=onCleanup(@()close_system(model,0));
G1=get_param([model '/DC_motor'],'Numerator');
G2=get_param([model '/DC_motor'],'Denominator');
assert(strcmp(G1,get_param([model '/DC_motor1'],'Numerator')))
assert(strcmp(G2,get_param([model '/DC_motor1'],'Denominator')))
fprintf('Motor from SLX %s / %s\n',G1,G2);
fprintf('Input %s, radius %s, supply %s V\n',get_param([model '/Constant'],'Value'),get_param([model '/Feedback_gain3'],'Gain'),get_param([model '/Supply'],'Gain'))
for name={'PI_controller2','PI_controller3'}
    b=[model '/' name{1}];fprintf('%s P/I/D: %s %s %s\n',b,get_param(b,'Kp'),get_param(b,'Ki'),get_param(b,'Kd'));
end
% Enable output logging only in memory.
in=Simulink.SimulationInput(model);
in=in.setModelParameter('SaveTime','on','TimeSaveName','tout','SaveState','on','StateSaveName','xout','SaveFormat','Array');
out=sim(in);
fprintf('SLX baseline %.5f s, %d time samples, peak absolute state %.8g\n',out.tout(end),numel(out.tout),max(abs(out.xout),[],'all'));
assert(out.tout(end)>=2.999 && all(isfinite(out.xout),'all'))
% Only a structural cross-check using the supplied classroom example.
ref=[44.94 -4.313 -198.96];
original=p4_model(m.motor,m.motor,ref,m.R,0,[],m.T);
[P,~]=hw9_plant(ref);
fprintf('Classroom body, current firmware gains, nominal wheels, illustrative only: rho %.8f\n',max(abs(pole(P))));
save(fullfile(dst,'nominal.mat'),'m','original');
end
