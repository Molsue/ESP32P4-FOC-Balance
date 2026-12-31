function check_assist6
% Software checks on the fixed digital part only. No vehicle data are generated.
[~,c]=assist6_model;
fprintf('MATLAB %s | V4 ASSIST6 | controller coefficients only\n',version)
fprintf('Ts=%.6g s, Rf=%.6g m\n',c.T,c.Rf)
t=(0:100)'*c.T; x=sin(.32*(0:100)')+.1*cos(.87*(0:100)');
J=[0;cumsum(x(1:end-1))]*c.T;
f=x*0;l=f;
for i=1:length(x)
    if i==1, a=0;b=0;else,a=f(i-1);b=l(i-1);end
    f(i)=a+c.T/(.025+c.T)*(x(i)-a);
    l(i)=b+c.T/(.070+c.T)*(x(i)-b);
end
ref=[.39*x+.16*J,225*x+20*J,.016*x+.020*J,f,l];
sys=[c.Cv;c.A;c.Cw;c.F;c.L];
err=max(abs(lsim(sys,x,t)-ref),[],1);
assert(max(err)<1e-9)
fprintf('Max mismatch Cv A Cw F L: %.4g %.4g %.4g %.4g %.4g\n',err)
fprintf('PASS: firmware recurrence vs discrete transfer functions, 101 samples.\n')
assert(abs(c.Rf-.03275)<1e-10)
assert(~isempty(which('p4_identify')))
fprintf('No hardware inference. R_eff, wheel and body fits remain unknown.\n')
end
