function [body,points]=p4_identify(runs)
% Each cell = one steady, unsaturated window [time_s, reference, v_m_s, pitch_rad, freq_Hz].
% Reference may be injected wheel speed only if EVERY run uses that same port.
n=numel(runs); f=zeros(n,1); H=f; V=f; Y=f;
for j=1:n
    z=runs{j}; t=z(:,1)-z(1,1); f(j)=z(1,5);
    assert(all(isfinite(z),'all') && all(diff(t)>0) && all(z(:,5)==f(j)) && f(j)>0)
    w=2*pi*f(j); X=[ones(size(t)) cos(w*t) sin(w*t)];
    assert(rank(X)==3 && t(end)*f(j)>=2,'Need >=2 steady periods')
    coef=X\z(:,2:4); ph=coef(2,:)-1i*coef(3,:);
    assert(min(abs(ph(1:2)))>1e-10,'No excitation or speed response')
    V(j)=ph(2)/ph(1); Y(j)=ph(3)/ph(1); H(j)=Y(j)/V(j);
end
[u,~,g]=unique(f); assert(numel(u)>=4 && all(accumarray(g,1)>=3))
s=2i*pi*f; A=[s -s.*H -H]; b=s.^2.*H;
M=[real(A);imag(A)]; assert(rank(M)==3)
body=(M\[real(b);imag(b)])';
fit=body(1)*s./(s.^2+body(2)*s+body(3));
points=table(f,V,Y,H,fit,abs(fit-H),'VariableNames',{'Hz','v_over_ref','pitch_over_ref','pitch_over_v','fit','abs_error'});
end
