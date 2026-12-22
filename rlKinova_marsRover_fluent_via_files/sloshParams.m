function P = sloshParams(randomize, gPlanet, sloshStream)
%SLOSHPARAMS M29 BOX surrogate, v2 nominal values and training ranges.
%   P = sloshParams()                       % nominal, Mars
%   P = sloshParams(false, 3.71)            % deterministic evaluation
%   P = sloshParams(true, 3.71, stream)     % one draw in kinovaResetFcn
%   P = sloshParams(true, 3.71)             % MATLAB global stream
%
% Keep three named inputs. The M28-compatible reset function checks
% nargin('sloshParams') to select its independent sloshStream branch.
% P is a 20-by-1 double vector for SloshSurrogateInterface and sloshEMMStep.
% The modal coefficients were calibrated at 3.71 m/s^2. Changing gPlanet
% retains the original interface and does not refit these coefficients.

if nargin < 1 || isempty(randomize)
    randomize = false;
end
if nargin < 2 || isempty(gPlanet)
    gPlanet = 3.71;
end
if ~((islogical(randomize) || isnumeric(randomize)) && isscalar(randomize) && ...
        isreal(randomize) && (randomize == 0 || randomize == 1))
    error('M29:Randomize', 'randomize must be a scalar 0 or 1.');
end
validateattributes(gPlanet, {'numeric'}, {'scalar','real','finite','positive'}, ...
    mfilename, 'gPlanet', 2);
gPlanet = double(gPlanet);

% Columns are lower bound, v2 nominal, upper bound.
% These independent uniform ranges cover the individual and joint fits
% for A1, A2, B1 and B2. They describe motion of the vessel in M28-F.
modes = [ ...
    1.6660   1.6810   1.6960   % 1  f_x   Hz
    1.9900   2.0100   2.0300   % 2  f_y   Hz
    0.0080   0.0140   0.0200   % 3  zeta_x
    0.0120   0.0200   0.0280   % 4  zeta_y
    0.0145   0.0185   0.0225   % 5  H_x   m
    0.0230   0.0265   0.0300]; % 6  H_y   m

P = zeros(20,1);
P(1:6) = modes(:,2);
% The rotation term identifies mu*H. Keep mu at the fitted reference
% values so the uncertainty in this product comes from H alone.
P(7:8) = [0.369; 0.2644];
P(9:11) = [0.100; 0.070; 0.068];         % box length, width, water depth (m)
P(12) = gPlanet;                          % reference gravity (m/s^2)
P(13:15) = [3.178e-4; 4.246e-4; 4.412e-4]; % inertia corrections (kg m^2)
P(16) = 0;                                % angular velocity in world axes
P(17:19) = [0; 0; -gPlanet];              % world gravity (m/s^2)
P(20) = 0.01;                             % Simulink exchange period (s)

if randomize
    % Keep eight draws per training episode to preserve stream alignment
    % with the M28 reset code. Draws 7 and 8 are intentionally unused.
    if nargin < 3 || isempty(sloshStream)
        u = rand(8,1);
    else
        u = rand(sloshStream,8,1);
    end
    P(1:6) = modes(:,1) + (modes(:,3) - modes(:,1)) .* u(1:6);
end
end
