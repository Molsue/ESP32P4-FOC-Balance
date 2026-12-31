function [P,meta]=hw9_plant(body,tau)
% Linearization of V4 ASSIST6, no clipping, boost, steering or current foldback.
% Columns of P: [domega, vref]. Rows: [v_axle, theta, v_feedback, wheel_ref].
% theta = -pitch. SI units. Encoders measure rotation relative to the body.
T=.005; R=.032; Rf=.03275; Kv=12; % nominal bus and small-signal modulation
mot=[6.96287e7 7273.458 4.184979e6]; % group-7 model, not a loaded measurement
s=tf('s'); z=tf('z',T);
J=T/(z-1); D=(z-1)/(T*z);
F=1/(1+.025*D); L=1/(1+.070*D);
Cv=.39+.16*J; A=225+20*J; Cw=.016+.020*J;
G=mot(1)/(s^2+mot(2)*s+mot(3));
% Each sample is the change of angle over the PREVIOUS period, divided by T.
Genc=minreal(c2d(G/s,T,'zoh')*D,1e-7);
W=minreal(feedback(Kv*Cw*Genc,F),1e-7); % unfiltered mean wheel speed per command
if nargin>1
    % Effective loaded loop. Fit only to the independent sine runs.
    assert(isscalar(tau) && tau>0)
    W=c2d(tf(1,[tau 1]),T,'zoh');
end
meta=struct('G',G,'Genc',Genc,'W',W,'Wfilter',minreal(W*F),'T',T,'R',R,'Rf',Rf,'Kv',Kv,'motor',mot);
P=[];
if nargin==0, return; end
assert(numel(body)==3 && all(isfinite(body)) && body(1)~=0)
B=tf([body(1) 0],[1 body(2) body(3)]);
% v = R*(w - theta_dot). Close this kinematic identity BEFORE sampling.
% X maps raw wheel speed to angle. Its second output models the gyro.
assert(abs(1+R*body(1))>1e-7,'Singular body conversion')
X=tf([R*body(1) 0],[1+R*body(1) body(2) body(3)]);
[ax,bx,cx,dx]=ssdata(ss(X));
Xz=c2d(ss(ax,bx,[cx;cx*ax],[dx;cx*bx]),T,'zoh');
% Assemble a single state update. Do not expand a high-order TF polynomial
% before closing feedback, which would create ill-conditioned cancellations.
% u = [wheel_ref, omega, ev, e_theta, cv_out, omega].
% y = [omega, theta, theta_dot, cv_out, upright_PI, ref_theta, vf].
blocks=append(ss(W),Xz,ss(Cv),ss(A),ss(L),ss(Rf*F));
M=zeros(6,7); M(1,[5 3])=[1 -8.125]; M(2,1)=1;
M(3,7)=1; M(4,[6 2])=[1 -1]; M(5,4)=1; M(6,1)=1;
N=zeros(6,2); N(1,1)=1; N(3,2)=-1;
O=zeros(4,7); O(1,[1 3])=[R -R]; O(2,2)=1; O(3,7)=1; O(4,:)=M(1,:);
E=zeros(4,2); E(4,1)=1;
[Ab,Bb,Cb,Db]=ssdata(blocks);
H=eye(7)-Db*M;
assert(rcond(H)>1e-10,'Check algebraic loop')
Yx=H\Cb; Yu=H\(Db*N);
P=ss(Ab+Bb*M*Yx,Bb*(M*Yu+N),O*Yx,O*Yu+E,T);
P.InputName={'domega','vref'}; P.OutputName={'v_axle','theta','v_feedback','wheel_ref'};
meta.B=B; meta.Xz=Xz;
end
