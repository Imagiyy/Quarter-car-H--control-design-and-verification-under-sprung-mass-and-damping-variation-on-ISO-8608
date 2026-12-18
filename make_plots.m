init_workspace                       % nominal ms, cs
names = {'Passive (0 control)','LQR','H-infinity'};
tag   = {'passive','lqr','hinf'};
sig   = {'tire_log','susp_log','acc_log','fa_log'};
ttl   = {'Dynamic Tire Deflection','Suspension Travel','Body Acceleration','Actuator Control Force'};
yl    = {'z_u - z_r (m)','z_s - z_u (m)','Body acceleration (m/s^2)','Actuator force f_a (N)'};
short = {'tire','susp','acc','force'};

res = cell(1,3);
for m = 1:3
    ctrl_mode = m;
    res{m} = sim('untitled','StopTime','10');
end
ctrl_mode = 1;

% --- road profile ---
f = figure('Color','w','Position',[100 100 700 380]);
plot(t, zr, 'Color',[0 0.3 0.7], 'LineWidth',1.2); grid on
set(gca,'XColor','k','YColor','k','Color','w','GridColor',[0.6 0.6 0.6]);
xlabel('Time (s)','Color','k'); ylabel('Road elevation z_r (m)','Color','k');
title('ISO 8608 Class C Road Profile (V = 20 m/s)','Color','k'); xlim([0 10]);
exportgraphics(f,'road_profile.png','Resolution',300);

% --- 12 response plots ---
for s = 1:4
    allv = cellfun(@(o) o.(sig{s})(:), res, 'UniformOutput', false);
    lim  = 1.1*max(abs(vertcat(allv{:})));
    for m = 1:3
        o = res{m};
        f = figure('Color','w','Position',[100 100 700 380]);
        plot(o.tout, o.(sig{s}), 'Color',[0 0.3 0.7], 'LineWidth',1.2); grid on
        set(gca,'XColor','k','YColor','k','Color','w','GridColor',[0.6 0.6 0.6]);
        xlabel('Time (s)','Color','k'); ylabel(yl{s},'Color','k');
        title([ttl{s} ' - ' names{m}],'Color','k');
        xlim([0 10]); ylim([-lim lim]);
        exportgraphics(f, sprintf('%s_%s.png', short{s}, tag{m}), 'Resolution',300);
        close(f);
    end
end
fprintf('Saved 13 PNGs in %s\n', pwd);