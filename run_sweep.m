init_workspace
mdl   = 'untitled';
vars  = {'nominal','+20pct','-20pct'};
names = {'Passive','LQR','Hinf'};
R   = zeros(3,3,7);
acc = cell(3,3);  tt = cell(3,3);

for v = 1:3
    pv = quarter_car_params(vars{v});
    ms = pv.ms;  cs = pv.cs;            % only plant values change
    for m = 1:3
        ctrl_mode = m;
        out = sim(mdl,'StopTime','10');
        R(v,m,:) = [rms(out.acc_log), max(abs(out.susp_log)), ...
            rms(out.tire_log), max(abs(out.tire_log)), ...
            max(abs(out.fa_log)), any(abs(out.fa_log) >= 2499), ...
            rms(out.fa_log)];
        acc{v,m} = out.acc_log;  tt{v,m} = out.tout;
    end
end

fprintf('\n%-8s %-8s %8s %9s %8s %8s %8s %6s\n', ...
    'Variant','Ctrl','rmsAcc','max|sd|','rmsTd','max|td|','max|fa|','Sat?');
for v = 1:3
    for m = 1:3
        fprintf('%-8s %-8s %8.3f %9.4f %8.4f %8.4f %8.0f %6d\n', ...
            vars{v}, names{m}, R(v,m,1), R(v,m,2), R(v,m,3), R(v,m,4), R(v,m,5), R(v,m,6));
    end
end

% Body acceleration across variants for each controller
figure('Color','w');
cols = {[0 0.447 0.741],[0.85 0.325 0.098],[0.466 0.674 0.188]};
sty  = {'-','--',':'};
for m = 1:3
    subplot(3,1,m); hold on
    for v = 1:3
        plot(tt{v,m}, acc{v,m}, 'Color',cols{v}, 'LineStyle',sty{v}, 'LineWidth',1.1);
    end
    grid on; ylabel('Body acc (m/s^2)'); title(names{m});
    if m == 1, legend({'Nominal','+20%','-20%'},'Location','northeast'); end
end
xlabel('Time (s)');

save('sweep_results.mat','R','vars','names');

% Reset to nominal
ms = p.ms; cs = p.cs; ctrl_mode = 1;