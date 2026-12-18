init_workspace
W_final = struct();  W_final.Wact = tf(0.1/p.fa_max);   % same weights as the design

vars = {'nominal','+20pct','-20pct','+30pct','-30pct'};
fprintf('--- Fixed H-inf controller (designed on -20%%) on each plant ---\n');
for i = 1:numel(vars)
    [~,~,Pv] = hinfinity_design(quarter_car_params(vars{i}), W_final);
    CL = lft(Pv, K_hinf_ss);                     % K_hinf_ss stays frozen
    fprintf('%-8s stable=%d   ||Tzw||_inf = %.3f\n', ...
        vars{i}, isstable(CL), norm(CL, inf));
end