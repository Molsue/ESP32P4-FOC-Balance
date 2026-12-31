function out=p4_model(L,R,body,r,h,Vq,T)
% L,R = [b a1 a0] for signed mechanical speed / volt = b/(s^2+a1*s+a0)
% body = [k d1 d0] for pitch / axle velocity = k*s/(s^2+d1*s+d0)
% v = r*((w1+w2)/2 + h*rate). Vq = signed volts per q for each wheel.
% No input selects a classroom algebra test only. Do not deploy its results.
if nargin==0
    disp('CLASSROOM STRUCTURE TEST ONLY - NO VEHICLE PREDICTION')
    L=[6.96287e7 7273.458 4.184979e6]; R=L;
    body=[44.94 -4.313 -198.96]; r=.034; h=0; Vq=[]; T=.005;
end
assert(r>0 && T>0 && all(isfinite([L R body r h T])))
I=eye(6); C=I([1 2 3 5],:); D=zeros(4,2);
Cv=r*(h*I(2,:)+(I(3,:)+I(5,:))/2);
A=[I(2,:);-body(3)*I(1,:)-body(2)*I(2,:);I(4,:);...
   -L(3)*I(3,:)-L(2)*I(4,:);I(6,:);-R(3)*I(5,:)-R(2)*I(6,:)];
A(2,:)=(A(2,:)+body(1)*r*(I(4,:)+I(6,:))/2)/(1-body(1)*r*h);
assert(abs(1-body(1)*r*h)>1e-6,'Singular acceleration coupling')
B=zeros(6,2); B(4,1)=L(1); B(6,2)=R(1);
P=ss(A,B,C,D); Pd=c2d(P,T,'zoh');
Ad=Pd.A; Bd=Pd.B;
out=struct('A',A,'B',B,'Cm',C,'D',D,'Cv',Cv,'Ad',Ad,'Bd',Bd);
out.rawRanks=[rank(ctrb(A,B)) rank(obsv(A,C))];
% Normalize each Krylov column before rank estimation to reduce scaling errors
U=ctrb(A,B); W=obsv(A,C)';
out.ranks=[rank(U./max(vecnorm(U),eps)) rank(W./max(vecnorm(W),eps))];
out.sampledRanks=[rank(ctrb(Ad,Bd)) rank(obsv(Ad,C))];
disp(out.rawRanks); disp(out.ranks); disp(out.sampledRanks);
if isempty(Vq),return,end
assert(numel(Vq)==2 && all(isfinite(Vq)) && all(Vq~=0))
% Linear baseline: ideal pitch/rate, current sample applied without computation delay.
% Last two states are previous filtered encoder speeds. No saturation/protection.
a=T/(.025+T); F=[a*C(3:4,:) (1-a)*eye(2)];
Q=repmat([3.6 .117 zeros(1,6)],2,1)+[.0015 .0055;.0055 .0015]*F;
M=[[Ad zeros(6,2)]+Bd*diag(Vq)*Q; F];
out.z=eig(M); out.rho=max(abs(out.z)); disp(out.rho)
end
