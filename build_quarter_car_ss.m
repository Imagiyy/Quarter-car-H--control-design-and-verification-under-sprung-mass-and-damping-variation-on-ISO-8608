function sys = build_quarter_car_ss(p)
%BUILD_QUARTER_CAR_SS  2-DOF quarter-car state-space model.
% States:  x = [sd; zs_dot; td; zu_dot],  sd = zs-zu,  td = zu-zr
% Inputs:  u = [zr_dot; fa]
% Outputs: y = [sd zs_dot td zu_dot zs_ddot]'
ms = p.ms; mu = p.mu; ks = p.ks; kt = p.kt; cs = p.cs; ct = p.ct;

A = [ 0      1      0     -1 ;
    -ks/ms -cs/ms  0      cs/ms ;
    0      0      0      1 ;
    ks/mu  cs/mu -kt/mu -(cs+ct)/mu ];

B = [ 0      0 ;
    0      1/ms ;
    -1      0 ;
    ct/mu -1/mu ];

C = [eye(4); -ks/ms, -cs/ms, 0, cs/ms];
D = [zeros(4,2); 0, 1/ms];

sys = ss(A,B,C,D);
sys.InputName  = {'zr_dot','fa'};
sys.OutputName = {'sd','zs_dot','td','zu_dot','zs_ddot'};
sys.StateName  = {'sd','zs_dot','td','zu_dot'};
sys.Name = sprintf('QuarterCar_%s', p.variant);
end