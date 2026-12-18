function [K, gamma, P, info] = hinfinity_design(p, W)
%HINFINITY_DESIGN  H-infinity synthesis for the quarter-car active suspension.
%   [K,gamma,P,info] = hinfinity_design(p, W)
%   W (optional) fields: Wab, Wsd, Wtd, Wact, Wroad
% Final weights (from sweep):
%   Wab  = makeweight(1.5,[8*2*pi,2],40)     comfort (multiplier a = 1)
%   Wact = tf(0.1/fa_max)                    force   (multiplier r = 0.1)
%   Wtd  = makeweight(0.2,[15*2*pi,1],5)     tire    (multiplier b = 1)
% Requires Robust Control Toolbox.
if nargin < 2, W = struct(); end
sys = build_quarter_car_ss(p);

if ~isfield(W,'Wab'),  W.Wab  = makeweight(1.5,[8*2*pi,2],40); end
if ~isfield(W,'Wsd'),  W.Wsd  = makeweight(2/p.sd_max,[10*2*pi,1/p.sd_max],0.05/p.sd_max); end
if ~isfield(W,'Wtd'),  W.Wtd  = makeweight(0.2,[15*2*pi,1],5); end
if ~isfield(W,'Wact'), W.Wact = tf(0.1/p.fa_max); end
if ~isfield(W,'Wroad'),W.Wroad = tf(1); end

sys.InputName  = {'zr_dot','fa'};
sys.OutputName = {'sd','zs_dot','td','zu_dot','zs_ddot'};

Wab  = W.Wab;   Wab.InputName  = 'zs_ddot'; Wab.OutputName  = 'z1';
Wsd  = W.Wsd;   Wsd.InputName  = 'sd';      Wsd.OutputName  = 'z2';
Wtd  = W.Wtd;   Wtd.InputName  = 'td';      Wtd.OutputName  = 'z3';
Wact = W.Wact;  Wact.InputName = 'fa';      Wact.OutputName = 'z4';
Wroad = W.Wroad; Wroad.InputName = 'w';     Wroad.OutputName = 'zr_dot';

s1 = sumblk('y1 = sd');
s2 = sumblk('y2 = zs_dot');
s3 = sumblk('y3 = zu_dot');

P = connect(sys, Wab, Wsd, Wtd, Wact, Wroad, s1, s2, s3, ...
    {'w','fa'}, {'z1','z2','z3','z4','y1','y2','y3'});

nmeas = 3;   % sd, zs_dot, zu_dot
ncon  = 1;   % fa
[K, ~, gamma, info] = hinfsyn(P, nmeas, ncon);
end