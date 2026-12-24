function mergeWarmupM28(fileA, fileB, fileOut)
%MERGEWARMUPM28  Join the warm-up replay buffers of two M28-F sessions into one file for importReplay28.
%   Both sessions must start from the same new agent (rng(1) in the M28 script) and stay in the
%   warm-up phase: fewer transitions than NumWarmStartSteps = 6000, so no learning.
%   The transitions are independent (SAC, NumStepsToLookAhead = 1, MLP), so their order does not matter.
%
%   Example:
%       mergeWarmupM28('A_Agent3.mat', 'B_Agent3.mat', 'Warmup_M28F_AB.mat')
%   Then, in the M28 script on the machine that continues:
%       importWarmup = true; warmupFile = "Warmup_M28F_AB.mat"; warmupCount = <total printed here>;
%       doTraining = true; resumeTraining = false; maxTrainingEpisodes = 24;
%   and the route state file of the second machine (after 6 episodes) in the working folder.
%
%   The label m27Reward (kappa 0, torque weight 0.05) is what importReplay28 checks: the M28 reward is
%   the M27 rule (M26 reward + r_torque 0.05), so the warm-up rewards need no recalculation.
%
%   Written 19.12.2026; not run in MATLAB here.

    A = load(fileA);
    B = load(fileB);
    agent = pickAgent(A, fileA);
    agentB = pickAgent(B, fileB);

    % The same policy collected both halves: identical actor outputs for a fixed observation.
    % If one session has learned, or the sessions started from different agents, the outputs differ.
    obs = {ones(35, 1)};
    assert(isequal(evaluate(getActor(agent), obs), evaluate(getActor(agentB), obs)), ...
        'M28:DifferentActors', ['The actors in %s and %s differ: the sessions did not start from ' ...
        'the same agent, or one of them has started learning.'], fileA, fileB);

    nA = agent.ExperienceBuffer.Length;
    nB = agentB.ExperienceBuffer.Length;
    assert(nA + nB < agent.ExperienceBuffer.MaxLength, 'M28:BufferFull', ...
        'The merged buffer would not fit into the replay memory of %s.', fileA);

    E = allExperiences(agentB.ExperienceBuffer);
    append(agent.ExperienceBuffer, E(:));

    m27Reward = struct('kappa', 0, 'torqueWeight', 0.05);
    mergeInfo = struct('FileA', string(fileA), 'FileB', string(fileB), 'nA', nA, 'nB', nB, ...
        'nTotal', agent.ExperienceBuffer.Length, 'Created', string(datetime('now')));
    save(fileOut, 'agent', 'm27Reward', 'mergeInfo');
    fprintf('Merged %d + %d = %d transitions into %s\n', nA, nB, agent.ExperienceBuffer.Length, fileOut);
end

function agent = pickAgent(S, file)
    if isfield(S, 'saved_agent')
        agent = S.saved_agent;
    elseif isfield(S, 'agent')
        agent = S.agent;
    else
        error('M28:NoAgent', 'The file %s contains no agent or saved_agent.', file);
    end
end
