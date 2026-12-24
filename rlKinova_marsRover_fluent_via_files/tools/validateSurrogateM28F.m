%% validateSurrogateM28F.m - slosh surrogate against Fluent on M28-F warm-up episodes
% What it does
%   1. Reads one or more UDF diagnostic logs (feed.dat.box_v2_2.csv in work_dir; several runs may be
%      appended in one file, one Fluent process is taken per file) and splits them into episodes at every
%      drop of flow time, numbered across the files. Prints one health line per episode and marks the
%      episodes with a clean start (water at rest at the first packet: energy < 1e-5 J). The first packet
%      comes at 0.0100 s, or at 0.0105 s when the reset read the golden case in mid-step and the UDF fix2
%      kept the pose out of that step (laptop B, 20.12): the water then waits one CFD step at rest. Pieces
%      with less than minEpisodeS of flow time (an aborted start, a crash) are listed but not used.
%   2. Physics check: the surrogate equation (sloshEMMStep on the MATLAB path, the code of the Simulink
%      block) is driven by the motion Fluent applied - a_O_F, alpha_F and gravity_used_F, rotated into
%      vessel axes with R_FB - and compared with the water COM in vessel axes (COM_L), packet by packet.
%   3. Fits f, zeta and the lever H per axis (fminsearch), leave-one-out over the episodes or on a split,
%      prints the spread and the lines for sloshParams.
%   4. Block check (with logger files): the inputs that the Simulink block computes from the pose, rebuilt
%      from the observations, with the two-tick delay (as checkSloshSurrogate, 16.12).
%   5. Saves the tables (CSV), the fits (MAT) and a figure of one test episode.
%
% Conventions, checked in Python on 19.12.2026 on the M28-F log (feed_dat_box_v2_2_1.csv):
%   - the inputs of packet k (the mean acceleration over the window that ends at packet k) drive the step
%     that ends at packet k; this timing fitted best;
%   - the start is the golden case at rest (state 0) at flow time 0;
%   - COM_L is measured from the actual walls (UDF_COM_MESH_CORRECTION 1).
%   Expected on that log (M28-F, 18-19.12) with fitStartState = false and the logger files of episodes
%   1 and 2 (scores from the agent start), from a Python run of the same steps on 19.12; episode 1 / 2:
%     current = M28-S nominal (1.667/2.014 Hz, zeta 0.027/0.078): R2 x 0.86/0.88, y 0.72/0.64, wave energy 0.51/0.48
%     v2:                     R2 x 0.99/0.98, y 0.99/0.98, wave energy 1.04/0.90
%     free decay C2 + theory: R2 x 0.93/0.98, y 0.635/0.724, wave energy 2.13/1.59
%     fold fitted on episode 2: f 1.690/2.020 Hz, zeta 0.0131/0.0171, H 18.6/27.2 mm -> episode 1: R2 0.985/0.967, energy 1.22
%     fold fitted on episode 1: f 1.686/2.003 Hz, zeta 0.0130/0.0224, H 16.6/27.9 mm -> episode 2: R2 0.995/0.949, energy 0.90
%   Episodes 3 and 4 of that log started with moving water (reset in mid-step) and are left out.
%   Expected on the logs of 20.12 (csvFiles = [A, B]; episodes here 1-2 = A1, A2, 3 = A3 if still running
%   (no logger file, scored from 0.3 s), 4-5 = B1, B2; useEpisodes = [1 2 4 5] for the four), from a Python
%   run of the same steps on 20.12; A1 / A2 / B1 / B2:
%     agent starts at packets 37 / 34 / 23 / 22
%     M28-S nominal: R2 x 0.86/0.88/0.75/0.79, y 0.72/0.64/0.79/0.69, wave energy 0.51/0.48/0.54/0.51
%     v2:            R2 x 0.99/0.98/0.97/0.98, y 0.99/0.98/0.97/0.95, wave energy 1.04/0.90/1.18/1.07
%     fit on all four: f 1.686/2.002 Hz, zeta 0.0115/0.0181, H 16.0/24.9 mm (fminsearch may differ in the 4th digit)
%   A1 and A2 repeat episodes 1 and 2 of 18.12 exactly, so v2 has seen them; B1, B2 and A3 are new to it.
%   H assumes mu = 0.369 / 0.2644 (P(7), P(8)); only the product mu*H is identified.
%
% Needs: sloshEMMStep.m and sloshParams.m (the versions in the Simulink model) on the path,
%        R2020a or later (exportgraphics). No toolbox beyond base MATLAB.
% Run time: reading the CSV 10-30 s, fits about 1-3 min.
% Written 19.12.2026, changed 20.12 (clean start by water energy, first window 0.01 s); not run in MATLAB here.

clear; clc;

%% Settings
% One or more UDF logs, for example the logs of both laptops: ["feed_A.csv", "feed_B.csv"].
csvFiles = "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/" + ...
    "rlKinova_marsRover_fluent_via_files/data/work_dir/feed.dat.box_v2_2.csv";
runPids = [];            % one Fluent process (column pid) per file; [] = the last one in each file
% Logger files of the same runs; from two laptops, for example
% [dir(fullfile("logs_A", "loggedData*.mat")); dir(fullfile("logs_B", "loggedData*.mat"))]. [] skips the block check.
logFiles = dir(fullfile("logs", "loggedData*.mat"));
useEpisodes = [];        % episode numbers as numbered here (all files in order); [] = all
fitMode = "loo";         % "loo" = leave one out; "split" = fit on fitEpisodes, test on the rest; "none"
fitEpisodes = [];        % for "split", e.g. [1 2] (laptop A); the test is on the other episodes of useEpisodes
fitStartState = false;   % true: episodes with a disturbed start get their own fitted start state
minEpisodeS = 2;         % pieces with less flow time (an aborted start, a crash) are not used, s
gPlanet = 3.71;
outTag = "surrogate_validation_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmm'));

%% Parameter sets
P0 = sloshParams(false, gPlanet);   % the surrogate on the path (for M28-S: its nominal)
assertLayout(P0, gPlanet);
sets = {
    "current sloshParams",    P0
    "v2 (19.12)",             setModes(P0, [1.681 2.010], [0.014 0.020], [0.0185 0.0265])
    "free decay C2 + theory", setModes(P0, [1.69288 2.04768], [0.0080 0.0078], [0.0178 0.0275])
    };

%% UDF log: the run and its episodes
need = ["time_wall_s", "pid", "t_s", "m_liq_kg", "E_slosh_kin_J", "loads_valid", "cfd_dt_s", ...
    "expected_skip", "COM_L_x_m", "COM_L_y_m", "a_O_F_x", "a_O_F_y", "a_O_F_z", ...
    "alpha_F_x", "alpha_F_y", "alpha_F_z", "gravity_used_F_x", "gravity_used_F_y", "gravity_used_F_z", ...
    "R_FB_00", "R_FB_01", "R_FB_02", "R_FB_10", "R_FB_11", "R_FB_12", "R_FB_20", "R_FB_21", "R_FB_22"];
EP = struct([]);
H = table();
for fi = 1:numel(csvFiles)
    opts = detectImportOptions(csvFiles(fi), 'VariableNamingRule', 'preserve');
    missing = setdiff(need, string(opts.VariableNames));
    assert(isempty(missing), 'Columns missing in %s: %s', csvFiles(fi), strjoin(missing, ', '));
    opts.SelectedVariableNames = cellstr(need);
    T = readtable(csvFiles(fi), opts);
    if isempty(runPids), pid = T.pid(end); else, pid = runPids(fi); end
    fprintf('%s: run pid %d, %d packets (Fluent processes in the file: %s)\n', csvFiles(fi), pid, ...
        nnz(T.pid == pid), mat2str(unique(T.pid, 'stable').'));
    T = T(T.pid == pid, :);
    epStart = [1; find(diff(T.t_s) < 0) + 1];           % flow time drops at every reset, also after a short piece
    epEnd = [epStart(2:end) - 1; height(T)];
    for j = 1:numel(epStart)
        S = T(epStart(j):epEnd(j), :);
        e = numel(EP) + 1;
        u = [S.gravity_used_F_x - S.a_O_F_x, S.gravity_used_F_y - S.a_O_F_y, S.gravity_used_F_z - S.a_O_F_z];
        EP(e).t = S.t_s;
        EP(e).gA = toVessel(S, u);                                          % apparent gravity, vessel axes
        EP(e).al = toVessel(S, [S.alpha_F_x, S.alpha_F_y, S.alpha_F_z]);    % angular acceleration, vessel axes
        EP(e).com = [S.COM_L_x_m, S.COM_L_y_m];                             % water COM shift, vessel axes
        EP(e).clean = S.E_slosh_kin_J(1) < 1e-5;                           % water at rest at the first packet
        EP(e).file = fi; EP(e).pid = pid; EP(e).runEpisode = j;
        nPk = height(S);
        secPerEx = (S.time_wall_s(end) - S.time_wall_s(1)) / max(nPk - 1, 1);
        H = [H; table(e, fi, pid, j, nPk, S.t_s(1), S.t_s(end), secPerEx, secPerEx*(nPk - 1)/3600, ...
            (S.m_liq_kg(end)/S.m_liq_kg(1) - 1)*1e6, S.E_slosh_kin_J(1), 100*mean(S.loads_valid > 0), ...
            S.cfd_dt_s(1), S.expected_skip(1), EP(e).clean, ...
            'VariableNames', {'episode', 'file', 'pid', 'run_episode', 'packets', 't_first_s', 't_last_s', ...
            's_per_exchange', 'hours', 'mass_drift_ppm', 'Ekin_first_J', 'loads_valid_pct', ...
            'cfd_dt_s', 'skip', 'clean_start'})]; %#ok<AGROW>
    end
end
nEp = numel(EP);
fprintf('\nEpisodes (numbered across the files):\n'); disp(H)
fprintf('Apparent gravity at the first packet of episode 1 (vessel axes): %s m/s^2, |g| %.3f\n', ...
    mat2str(EP(1).gA(1, :), 4), norm(EP(1).gA(1, :)));

use = useEpisodes;
if isempty(use), use = 1:nEp; end
use = use(:).';
short = use(arrayfun(@(E) E.t(end), EP(use)) < minEpisodeS);
if ~isempty(short)
    fprintf('Left out, less than %.1f s of flow time (aborted start or crash): %s\n', minEpisodeS, mat2str(short));
    use = setdiff(use, short, 'stable');
end
bad = use(~[EP(use).clean]);
if ~isempty(bad) && ~fitStartState
    fprintf('Left out, disturbed start (fitStartState = true keeps them): %s\n', mat2str(bad));
    use = setdiff(use, bad, 'stable');
end
assert(~isempty(use), 'No episode left to check.');

%% Logger files: match to the CSV episodes, agent start, block check
agentStart = nan(1, nEp);
B = {};
for i = 1:numel(logFiles)
    f = fullfile(logFiles(i).folder, logFiles(i).name);
    [~, folderName] = fileparts(logFiles(i).folder);
    logName = [folderName '/' logFiles(i).name];
    O = loadObservations(f);
    [e, off, c, dMax] = matchEpisode(O, EP, P0(9)/2);
    if isnan(e) || c < 0.999
        fprintf('%s: no episode here matches (best correlation %.4f), skipped\n', logName, c);
        continue
    end
    agentStart(e) = off + 1;
    fprintf('%s -> episode %d: agent starts at packet %d (t = %.2f s), corr %.6f, max |obs - COM_L| %.2g mm\n', ...
        logName, e, off + 1, EP(e).t(off + 1), c, dMax*1e3);
    for s = 1:size(sets, 1)
        r = blockCheck(O, sets{s, 2});
        B(end + 1, :) = {logName, e, char(sets{s, 1}), r(1), r(2), r(3), r(4)}; %#ok<AGROW>
    end
end
if ~isempty(B)
    Bt = cell2table(B, 'VariableNames', {'log', 'episode', 'set', 'R2_com_x', 'R2_com_y', ...
        'R2_wave_x', 'R2_wave_y'});
    fprintf('\nBlock check (inputs rebuilt from the observations, two-tick delay):\n'); disp(Bt)
    writetable(Bt, outTag + "_block.csv");
end

%% Physics check of the parameter sets
rows = {};
for s = 1:size(sets, 1)
    for e = use
        [X, s0] = simulate(EP(e), sets{s, 2}, fitStartState && ~EP(e).clean);
        M = scoreEpisode(EP(e), X, firstPacket(EP(e), agentStart(e)));
        rows(end + 1, :) = {e, char(sets{s, 1}), 'check', M(1), M(2), M(3), M(4), M(5), any(s0 ~= 0)}; %#ok<AGROW>
    end
end

%% Fits: leave one out (or split), then all episodes
folds = struct('fit', {}, 'test', {});
switch fitMode
    case "loo"
        if numel(use) >= 2
            for i = use, folds(end + 1) = struct('fit', setdiff(use, i, 'stable'), 'test', i); end %#ok<SAGROW>
        end
    case "split"
        assert(~isempty(fitEpisodes), 'Set fitEpisodes for fitMode "split".');
        folds(1) = struct('fit', fitEpisodes(:).', 'test', setdiff(use, fitEpisodes, 'stable'));
end
Pstart = sets{2, 2};          % the fits start from v2
fits = {}; Pfold = cell(1, numel(folds));
for j = 1:numel(folds)
    fprintf('Fit %d of %d on episodes %s ...\n', j, numel(folds), mat2str(folds(j).fit));
    Pf = Pstart;
    for ax = 1:2, Pf = fitAxis(EP(folds(j).fit), Pf, ax, fitStartState); end
    Pfold{j} = Pf;
    fits(end + 1, :) = {j, mat2str(folds(j).fit), Pf(1), Pf(3), Pf(5)*1e3, Pf(2), Pf(4), Pf(6)*1e3}; %#ok<AGROW>
    for e = folds(j).test
        [X, s0] = simulate(EP(e), Pf, fitStartState && ~EP(e).clean);
        M = scoreEpisode(EP(e), X, firstPacket(EP(e), agentStart(e)));
        rows(end + 1, :) = {e, 'fit without this episode', 'test', M(1), M(2), M(3), M(4), M(5), any(s0 ~= 0)}; %#ok<AGROW>
    end
end
Pall = [];
if fitMode ~= "none"
    fprintf('Fit on all episodes %s ...\n', mat2str(use));
    Pall = Pstart;
    for ax = 1:2, Pall = fitAxis(EP(use), Pall, ax, fitStartState); end
    fits(end + 1, :) = {0, mat2str(use), Pall(1), Pall(3), Pall(5)*1e3, Pall(2), Pall(4), Pall(6)*1e3};
end

%% Tables
Rt = cell2table(rows, 'VariableNames', {'episode', 'set', 'role', 'R2_x', 'R2_y', ...
    'rmse_x_mm', 'rmse_y_mm', 'wave_energy_ratio', 'start_fitted'});
fprintf('\nSurrogate vs Fluent, packet by packet, from the agent start (or 0.3 s):\n'); disp(Rt)
disp(groupsummary(Rt, 'set', 'mean', {'R2_x', 'R2_y', 'wave_energy_ratio'}))
writetable(H, outTag + "_episodes.csv");
writetable(Rt, outTag + "_results.csv");
if ~isempty(fits)
    Ft = cell2table(fits, 'VariableNames', {'fold', 'fit_episodes', 'f_x_Hz', 'zeta_x', 'H_x_mm', ...
        'f_y_Hz', 'zeta_y', 'H_y_mm'});
    fprintf('\nFitted parameters (fold 0 = all episodes):\n'); disp(Ft)
    writetable(Ft, outTag + "_fits.csv");
    loo = Ft(Ft.fold > 0, :);
    if height(loo) >= 2
        fprintf('Spread over the folds: f_x %.4f-%.4f, f_y %.4f-%.4f Hz; zeta_x %.4f-%.4f, zeta_y %.4f-%.4f; H_x %.1f-%.1f, H_y %.1f-%.1f mm\n', ...
            min(loo.f_x_Hz), max(loo.f_x_Hz), min(loo.f_y_Hz), max(loo.f_y_Hz), min(loo.zeta_x), max(loo.zeta_x), ...
            min(loo.zeta_y), max(loo.zeta_y), min(loo.H_x_mm), max(loo.H_x_mm), min(loo.H_y_mm), max(loo.H_y_mm));
    end
end
if ~isempty(Pall)
    fprintf('\nFor sloshParams (fit on episodes %s; mu kept at %.4f / %.4f):\n', mat2str(use), Pall(7), Pall(8));
    fprintf('P(1) = %.4f;  P(2) = %.4f;     %% f_x, f_y, Hz\n', Pall(1), Pall(2));
    fprintf('P(3) = %.4f;  P(4) = %.4f;     %% zeta_x, zeta_y\n', Pall(3), Pall(4));
    fprintf('P(5) = %.5f; P(6) = %.5f;    %% H_x, H_y, m\n', Pall(5), Pall(6));
end
save(outTag + ".mat", 'H', 'Rt', 'sets', 'Pfold', 'Pall', 'folds', 'use', 'runPids', 'csvFiles');

%% Figure: one test episode
ePlot = use(end); jPlot = 0;
if ~isempty(folds) && ~isempty(folds(end).test), jPlot = numel(folds); ePlot = folds(jPlot).test(1); end
startFit = fitStartState && ~EP(ePlot).clean;
fig = figure('Color', 'w', 'Position', [100 100 1000 620]);
lab = {'x', 'y'};
for ax = 1:2
    subplot(2, 1, ax); hold on; box off;
    plot(EP(ePlot).t, EP(ePlot).com(:, ax)*1e3, 'k', 'LineWidth', 1.4, 'DisplayName', 'Fluent');
    X = simulate(EP(ePlot), sets{1, 2}, startFit);
    plot(EP(ePlot).t, X(:, ax)*1e3, '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, 'DisplayName', sets{1, 1});
    X = simulate(EP(ePlot), sets{2, 2}, startFit);
    plot(EP(ePlot).t, X(:, ax)*1e3, 'Color', [0.12 0.37 0.75], 'LineWidth', 0.9, 'DisplayName', sets{2, 1});
    if jPlot > 0
        X = simulate(EP(ePlot), Pfold{jPlot}, startFit);
        plot(EP(ePlot).t, X(:, ax)*1e3, 'Color', [0.80 0.25 0.20], 'LineWidth', 0.9, ...
            'DisplayName', "fit on episodes " + mat2str(folds(jPlot).fit));
    end
    ylabel(sprintf('Water COM shift %s, mm', lab{ax}));
    if ax == 1
        legend('Location', 'northeast', 'Box', 'off');
        title(sprintf('Episode %d (file %d, pid %d, episode %d of that run)', ePlot, ...
            EP(ePlot).file, EP(ePlot).pid, EP(ePlot).runEpisode));
    end
end
xlabel('Time since liquid start, s');
exportgraphics(fig, outTag + "_episode" + ePlot + ".png", 'Resolution', 200);
fprintf('\nSaved %s_*.csv, %s.mat and %s_episode%d.png\n', outTag, outTag, outTag, ePlot);

%% Local functions
function assertLayout(P, g)
% sloshEMMStep reads f (1-2), zeta (3-4), H (5-6), mu (7-8), L, W, h (9-11), g0 (12) and the period (20).
assert(numel(P) >= 20, 'sloshParams returned %d values; sloshEMMStep needs at least 20.', numel(P));
assert(abs(P(9) - 0.100) < 1e-9 && abs(P(10) - 0.070) < 1e-9 && abs(P(11) - 0.068) < 1e-9, ...
    'P(9:11) should be L, W, h = 0.100, 0.070, 0.068 m: the parameter layout differs from sloshEMMStep.');
assert(abs(P(12) - g) < 1e-9 && abs(P(20) - 0.01) < 1e-12, 'P(12) should be g0 and P(20) the call period 0.01 s.');
fprintf('sloshParams on the path: f %.3f / %.3f Hz, zeta %.3f / %.3f, H %.1f / %.1f mm, mu %.4f / %.4f\n', ...
    P(1), P(2), P(3), P(4), 1e3*P(5), 1e3*P(6), P(7), P(8));
end

function P = setModes(P, f, z, Hl)
P(1:2) = f; P(3:4) = z; P(5:6) = Hl;
end

function v = toVessel(S, u)
% u: N x 3 in Fluent axes. The columns of R_FB are the vessel axes in Fluent axes, so v = R_FB' * u.
v = [S.R_FB_00.*u(:, 1) + S.R_FB_10.*u(:, 2) + S.R_FB_20.*u(:, 3), ...
     S.R_FB_01.*u(:, 1) + S.R_FB_11.*u(:, 2) + S.R_FB_21.*u(:, 3), ...
     S.R_FB_02.*u(:, 1) + S.R_FB_12.*u(:, 2) + S.R_FB_22.*u(:, 3)];
end

function X = runModel(E, P, s)
% One sloshEMMStep call per packet; the first window is 0.01 s long (from flow time 0 when the first
% packet comes at 0.0100 s; after a 0.0105 s start the extra CFD step at rest is left out).
N = numel(E.t); X = zeros(N, 2); tPrev = E.t(1) - 0.01;
for k = 1:N
    P(20) = E.t(k) - tPrev; tPrev = E.t(k);
    s = sloshEMMStep(s, E.gA(k, :).', E.al(k, :).', P);
    X(k, :) = [s(1), s(3)];
end
end

function [X, s0] = simulate(E, P, fitStart)
% From rest; with fitStart, the start state that fits best (the model is linear in it, so it is
% a least-squares solve over the free responses with the same g_z history).
X = runModel(E, P, zeros(4, 1));
s0 = zeros(4, 1);
if fitStart
    Eh = E; Eh.gA(:, 1:2) = 0; Eh.al(:) = 0;
    for ax = 1:2
        J = zeros(numel(E.t), 2);
        for j = 1:2
            st = zeros(4, 1); st(2*ax - 2 + j) = 1;
            Xh = runModel(Eh, P, st); J(:, j) = Xh(:, ax);
        end
        c = J \ (E.com(:, ax) - X(:, ax));
        X(:, ax) = X(:, ax) + J*c;
        s0(2*ax - 1:2*ax) = c;
    end
end
end

function k0 = firstPacket(E, agentStart)
if ~isnan(agentStart), k0 = agentStart; else, k0 = find(E.t >= 0.3, 1); end
end

function M = scoreEpisode(E, X, k0)
% [R2_x R2_y rmse_x_mm rmse_y_mm wave_energy_ratio] from packet k0 on.
c = E.com(k0:end, :); m = X(k0:end, :);
R2 = 1 - sum((c - m).^2) ./ sum((c - mean(c)).^2);
rmse = sqrt(mean((c - m).^2))*1e3;
A2f = waveA2(E, E.com); A2m = waveA2(E, X);
M = [R2, rmse, mean(A2m(k0:end))/mean(A2f(k0:end))];
end

function A2 = waveA2(E, X)
% Squared wave amplitude as in rSloshQuad: shift from the quasi-static level (apparent gravity smoothed
% over 30 ms) and rate / omega, both axes.
beta = 0.01/(0.03 + 0.01);
g = E.gA;
for k = 2:size(g, 1), g(k, :) = g(k - 1, :) + beta*(E.gA(k, :) - g(k - 1, :)); end
gz = max(abs(g(:, 3)), 0.5);
K = [0.100^2, 0.070^2]/(12*0.068);
w = 2*pi*[1.69, 2.05];
dev = X - K.*g(:, 1:2)./gz;
rate = [gradient(X(:, 1), E.t), gradient(X(:, 2), E.t)];
A2 = sum(dev.^2 + (rate./w).^2, 2);
end

function P = fitAxis(EPs, P, ax, fitStart)
% f, log(zeta) and H in mm of one axis; the other axis is not touched.
q0 = [P(ax), log(P(2 + ax)), P(4 + ax)*1e3];
opt = optimset('Display', 'off', 'TolX', 1e-7, 'TolFun', 1e-12, 'MaxFunEvals', 4000, 'MaxIter', 4000);
q = fminsearch(@(q) costAxis(q, EPs, P, ax, fitStart), q0, opt);
P = setAxis(P, ax, q);
end

function J = costAxis(q, EPs, P, ax, fitStart)
if q(1) < 0.5 || q(1) > 4 || q(3) < -100 || q(3) > 200, J = 1e12; return; end
P = setAxis(P, ax, q);
J = 0;
for i = 1:numel(EPs)
    X = simulate(EPs(i), P, fitStart && ~EPs(i).clean);
    J = J + mean((X(:, ax) - EPs(i).com(:, ax)).^2)*1e6;    % mm^2
end
end

function P = setAxis(P, ax, q)
P(ax) = q(1); P(2 + ax) = exp(q(2)); P(4 + ax) = q(3)/1e3;
end

function O = loadObservations(f)
% Observations (N x 35) from a logger file: episodeData.Experience is a struct array, one per step.
S = load(f, 'episodeData');
ex = S.episodeData.Experience;
if iscell(ex), ex = ex{1}; end
assert(isstruct(ex) && isfield(ex, 'Observation'), 'Unexpected Experience format in %s', f);
O = cell2mat(arrayfun(@(e) reshape(obsOf(e), 1, []), ex(:), 'UniformOutput', false));
end

function o = obsOf(e)
o = e.Observation;
if iscell(o), o = o{1}; end
end

function [eBest, offBest, cBest, dMax] = matchEpisode(O, EP, Lhalf)
% The CSV episode and packet offset where the observed COM x (input 13 x L/2) matches COM_L x.
x = O(:, 13)*Lhalf;
eBest = NaN; offBest = NaN; cBest = -Inf; dMax = NaN;
for e = 1:numel(EP)
    c = EP(e).com(:, 1);
    for off = 0:min(120, numel(c) - 100)
        n = min(numel(x), numel(c) - off);
        r = corrcoef(x(1:n), c(off + 1:off + n));
        if r(1, 2) > cBest
            cBest = r(1, 2); eBest = e; offBest = off;
            dMax = max(abs(x(1:n) - c(off + 1:off + n)));
        end
    end
end
end

function r = blockCheck(O, P)
% As checkSloshSurrogate (16.12): velocity (22-24, x 0.6 m/s) and angular velocity (19-21, x 2 rad/s) in
% vessel axes, g_loc (29-31). a = dv/dt + wbar x v, alpha likewise, apparent gravity g0*g_loc - a.
% The state after the step with the inputs of tick k is compared with the COM recorded at k+2.
% Returns [R2_com_x R2_com_y R2_wave_x R2_wave_y]; wave = COM minus the quasi-static shift.
Ts = 0.01; lag = 2; g0 = P(12); L = P(9); W = P(10); h = P(11);
N = size(O, 1);
com = O(:, 13:14).*[L/2, W/2];
dcom = O(:, 16:17)*0.2;
w = O(:, 19:21)*2.0; v = O(:, 22:24)*0.6; g = O(:, 29:31);
aV = zeros(N, 3); al = zeros(N, 3);
for k = 2:N
    wbar = 0.5*(w(k, :) + w(k - 1, :));
    aV(k, :) = (v(k, :) - v(k - 1, :))/Ts + cross(wbar, v(k - 1, :));
    al(k, :) = (w(k, :) - w(k - 1, :))/Ts + cross(wbar, w(k - 1, :));
end
gA = g0*g - aV;
P(20) = Ts;
k0 = 2; kEnd = N - lag;
s = [com(k0 + lag, 1); dcom(k0 + lag, 1); com(k0 + lag, 2); dcom(k0 + lag, 2)];
X = zeros(kEnd - k0 + 1, 2); X(1, :) = s([1 3]).';
for k = k0 + 1:kEnd
    s = sloshEMMStep(s, gA(k, :).', al(k, :).', P);
    X(k - k0 + 1, :) = s([1 3]).';
end
rec = com(k0 + lag:N, :);
gz = max(abs(gA(k0:kEnd, 3)), 0.1*g0);
xeq = [L^2/(12*h)*gA(k0:kEnd, 1)./gz, W^2/(12*h)*gA(k0:kEnd, 2)./gz];
R2com = 1 - sum((rec - X).^2)./sum((rec - mean(rec)).^2);
wr = rec - xeq;
R2wave = 1 - sum((rec - X).^2)./sum((wr - mean(wr)).^2);
r = [R2com, R2wave];
end
