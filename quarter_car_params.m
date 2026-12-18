function p = quarter_car_params(variant)
%QUARTER_CAR_PARAMS  Nominal and perturbed parameter sets (2-DOF quarter car).
%   p = quarter_car_params('nominal' | '+20pct' | '-20pct' | '+30pct' | '-30pct')
%   Perturbation is applied to sprung mass ms and suspension damping cs.
if nargin < 1, variant = 'nominal'; end

ms0 = 290;      % sprung mass, kg
mu0 = 59;       % unsprung mass, kg
ks0 = 16812;    % suspension stiffness, N/m
kt0 = 190000;   % tire stiffness, N/m
cs0 = 1000;     % suspension damping, Ns/m
ct0 = 50;       % tire damping, Ns/m

switch lower(variant)
    case {'nominal','nom',''}, pct = 0;
    case '+20pct',             pct = +0.20;
    case '-20pct',             pct = -0.20;
    case '+30pct',             pct = +0.30;
    case '-30pct',             pct = -0.30;
    otherwise
        error('quarter_car_params:badVariant', ...
            'Unknown variant "%s". Use nominal, +20pct, -20pct, +30pct, -30pct.', variant);
end

p.ms = ms0*(1+pct);
p.cs = cs0*(1+pct);
p.mu = mu0;
p.ks = ks0;
p.kt = kt0;
p.ct = ct0;
p.variant = variant;
p.g = 9.81;

p.fa_max = 2500;   % N, actuator force limit
p.sd_max = 0.10;   % m, suspension stroke limit
end