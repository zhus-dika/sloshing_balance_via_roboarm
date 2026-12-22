function advanceEnvStreamM28(stateFile, nEpisodes)
%ADVANCEENVSTREAMM28  Route-generator state after nEpisodes M28 training episodes (seed 27).
%   Repeats the draws of kinovaResetFcn (M28 script, 18.12) in the same order: route, target speed,
%   target acceleration, gap liquid -> SAC, drive start. A second machine that starts training with
%   this state file continues the route sequence of the first machine.
%   Run it in the M28 working folder of the second machine (it reads data/rover_paths_smooth_v3.mat),
%   before the first training run there.
%
%   Example (second laptop takes episodes 4-6 of the warm-up):
%       advanceEnvStreamM28('envStreamState_M28_fluent_x5.mat', 3)
%   It should print paths 2128, 4898, 4435 with speeds 0.222, 0.234, 0.229 m/s (episodes 1-3 of
%   M28-F, 18.12). The first episode on the second laptop should then print
%   Path 1627 | ... | speed 0.156 m/s | accel 0.098 m/s^2.
%
%   Written 19.12.2026; not run in MATLAB here. If kinovaResetFcn changes its draws, change this too.

    Ts = 0.01;                                          % as in the M28 script
    paths = load('data/rover_paths_smooth_v3.mat');
    allPaths = struct2cell(paths);
    evalRoutes = [984 3023 3161 3406 3443 3560];        % excluded from training, as in kinovaResetFcn
    pool = setdiff(1:numel(allPaths), evalRoutes);

    envStream = RandStream('mt19937ar', 'Seed', 27);
    sloshStream = RandStream('mt19937ar', 'Seed', 11);  % not used with Fluent; kept as in a fresh run

    for k = 1:nEpisodes
        idx = pool(randi(envStream, numel(pool)));                 % route
        speed = 0.10 + (0.25 - 0.10) * rand(envStream);            % target speed (MinSpeed, MaxSpeed)
        accel = 0.05 + 0.06 * rand(envStream);                     % target acceleration
        randi(envStream, [ceil(0.20 / Ts), floor(0.40 / Ts)]);     % gap between liquid start and SAC start
        rand(envStream);                                           % drive start delay
        fprintf('episode %d: path %d, speed %.3f m/s, accel %.3f m/s^2\n', k, idx, speed, accel);
    end

    if isfile(stateFile)
        error('M28:StateFileExists', ...
            'The file %s already exists. Move it away first, so that a real run state is not overwritten.', stateFile);
    end
    envState = envStream.State;
    sloshState = sloshStream.State;
    save(stateFile, 'envState', 'sloshState');
    fprintf('Saved the route state after %d episodes to %s\n', nEpisodes, stateFile);
end
