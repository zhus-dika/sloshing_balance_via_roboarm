function [m, c, I, Ip, cLiquid, Fslosh, Mslosh, loadsValid, t] = ...
    decode_feed_box_v2_2(u, shellMass, shellCom, requireLoads)
% Decode a 30-number BOX_V2_2 packet. SI units, vessel axes, datum at inner bottom.
% GVM: m -> m; c -> com; I -> full 3x3 time-varying inertia tensor.
% Ip is an auxiliary [Iyz Izx Ixy] vector, NOT a separate dynamic GVM port.
% cLiquid remains the liquid COM for observations; it is not always GVM COM.
% Fslosh/Mslosh -> External Force and Torque, Attached Frame, at the same datum.
% Do not apply F_wall in addition to a GVM that already contains liquid mass.
% Pure decoder; does not alter exchange timing or introduce Unit Delay.
% MATLAB/Simulink execution was not available when this helper was prepared.
if nargin < 2, shellMass = 0; end
if nargin < 3, shellCom = zeros(3,1); end
if nargin < 4, requireLoads = true; end
u = u(:);
shellCom = shellCom(:);
assert(numel(u) == 30, 'BOX_V2_2 requires exactly 30 fields.');
assert(all(isfinite(u)), 'Nonfinite feed packet.');
assert(numel(shellCom) == 3 && all(isfinite(shellCom)), 'Invalid shell COM.');
assert(isscalar(shellMass) && isfinite(shellMass) && shellMass >= 0, 'Invalid shell mass.');
m = u(2);
mLiquid = u(3);
assert(m > 0 && mLiquid > 0, 'Nonpositive mass.');
assert(abs(m - mLiquid - shellMass) <= 1e-8 + 1e-7*m, ...
    'Shell mass in reader and UDF does not agree.');
cLiquid = u(4:6);
c = (mLiquid*cLiquid + shellMass*shellCom)/m;
I = [u(7),u(10),u(12);u(10),u(8),u(11);u(12),u(11),u(9)];
Ip = [u(11); u(12); u(10)]; % UDF stores xy,yz,xz; Simscape wants yz,zx,xy.
lambda = eig(I);
assert(all(lambda > 0) && 2*max(lambda) <= sum(lambda) + 1e-10, ...
    'Nonphysical inertia tensor.');
assert(u(30) >= 0 && u(30) == floor(u(30)), 'Invalid load-step count.');
loadsValid = u(30) > 0;
if ~loadsValid
    assert(all(u(17:29) == 0), 'Invalid loads must have zero load fields.');
end
if requireLoads
    assert(loadsValid, 'UDF marked loads invalid; inspect configuration and CSV.');
end
Fslosh = u(23:25); % N, already force of the fluid on the vessel.
Mslosh = u(26:28); % N*m, about vessel datum O.
t = u(1);
end
