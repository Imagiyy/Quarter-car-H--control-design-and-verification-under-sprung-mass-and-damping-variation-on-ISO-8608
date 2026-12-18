% init_workspace.m  -- script, so variables land in the base workspace
p  = quarter_car_params('nominal');
ms = p.ms; mu = p.mu; ks = p.ks; kt = p.kt; cs = p.cs; ct = p.ct;   % mu must stay a number

[K_lqr, ~]         = lqr_and_passive(p);

W_final = struct();  W_final.Wact = tf(0.1/p.fa_max);
[K_hinf_ss, gamma] = hinfinity_design(quarter_car_params('-20pct'), W_final);
fprintf('gamma (nominal) = %.4f\n', gamma);

[t, zr, zr_dot] = road_profiles('iso8608', ...
    struct('Tend',10,'dt',1e-3,'V',20,'roadClass','C','seed',42));
road_signal = [t, zr];
fprintf('Road: std = %.4f m, max|zr| = %.4f m\n', std(zr), max(abs(zr)));

ctrl_mode = 1;   % 1 = Passive, 2 = LQR, 3 = Hinf