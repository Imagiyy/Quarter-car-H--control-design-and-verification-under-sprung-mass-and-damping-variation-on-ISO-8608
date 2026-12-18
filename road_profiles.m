function [t, zr, zr_dot] = road_profiles(kind, opts)
%ROAD_PROFILES  Road elevation zr(t) and derivative zr_dot(t).
%   [t,zr,zr_dot] = road_profiles('bump',    opts)
%   [t,zr,zr_dot] = road_profiles('iso8608', opts)
% opts: Tend (5), dt (1e-3), V (20 m/s)
%   bump:    bumpHeight (0.05), bumpWidth (0.5), bumpStart (1.0)
%   iso8608: roadClass ('C'), n0 (0.1), seed ([])
if nargin < 2, opts = struct(); end
opts = set_default(opts,'Tend',5);
opts = set_default(opts,'dt',1e-3);
opts = set_default(opts,'V',20);

t = (0:opts.dt:opts.Tend)';

switch lower(kind)
    case 'bump'
        opts = set_default(opts,'bumpHeight',0.05);
        opts = set_default(opts,'bumpWidth',0.5);
        opts = set_default(opts,'bumpStart',1.0);
        h = opts.bumpHeight; w = opts.bumpWidth; t0 = opts.bumpStart;
        dur = w/opts.V;
        zr = zeros(size(t));
        in_bump = (t >= t0) & (t <= t0+dur);
        zr(in_bump) = (h/2)*(1 - cos(2*pi*(t(in_bump)-t0)/dur));
        zr_dot = gradient(zr, opts.dt);

    case {'iso8608','iso','random'}
        opts = set_default(opts,'roadClass','C');
        opts = set_default(opts,'n0',0.1);
        opts = set_default(opts,'seed',[]);

        classGd = struct('A',8e-6,'B',32e-6,'C',128e-6,'D',512e-6,'E',2048e-6);
        cls = upper(opts.roadClass);
        if ~isfield(classGd,cls)
            error('road_profiles:badClass','roadClass must be one of A..E');
        end
        Gd0 = classGd.(cls);
        n0  = opts.n0;
        if ~isempty(opts.seed), rng(opts.seed); end

        L  = opts.V*opts.Tend;            % distance travelled, m
        Nx = length(t);

        n = (0:floor(Nx/2))'/L;           % spatial frequency, cycles/m
        n(1) = n(2)/10;                   % avoid n = 0
        Gd = Gd0*(n/n0).^(-2);            % ISO 8608 PSD

        Nf    = length(n);
        phase = 2*pi*rand(Nf,1);
        amp   = sqrt(2*Gd/L);
        Xpos  = amp.*exp(1i*phase);

        full_spec = zeros(Nx,1);
        full_spec(1:Nf) = Xpos;
        full_spec(end:-1:end-Nf+2) = conj(Xpos(2:end));

        zr_x = real(ifft(full_spec))*Nx/2;   % FIX 1: /2 (mirrored half doubles amplitude)
        zr_x = zr_x - mean(zr_x);
        zr_x = zr_x - zr_x(1);               % FIX 2: start at zero elevation

        zr = zr_x(1:Nx);
        zr_dot = gradient(zr, opts.dt);

    otherwise
        error('road_profiles:badKind','kind must be ''bump'' or ''iso8608''');
end
end

function s = set_default(s, field, val)
if ~isfield(s,field) || isempty(s.(field)), s.(field) = val; end
end