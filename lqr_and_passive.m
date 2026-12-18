function [K_lqr, sys_passive] = lqr_and_passive(p, w)
%LQR_AND_PASSIVE  LQR gain (fa = -K*x) and the passive model (fa = 0).
% Cost: acc*zs_ddot^2 + sd*sd^2 + td*td^2 + fa*fa^2
% Chosen from the weight sweep: s=1, rf=1e-6.
sys = build_quarter_car_ss(p);
if nargin < 2 || isempty(w)
    w = struct('acc',1,'sd',400,'td',2500,'fa',1e-6);
end
A  = sys.A;
Bu = sys.B(:,2);
C1 = sys.C(5,:);
D1 = sys.D(5,2);                         % zs_ddot = C1*x + D1*fa

Q = w.acc*(C1'*C1) + diag([w.sd 0 w.td 0]);
R = w.fa + w.acc*D1^2;
N = w.acc*C1'*D1;

K_lqr = lqr(A, Bu, Q, R, N);
sys_passive = sys;
end