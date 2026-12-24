classdef SloshBaselineAgent < rl.agent.CustomAgent
%SLOSHBASELINEAGENT  Controllers S, H, T and TS for the RL Agent block (no training).
%
%   agent = SloshBaselineAgent(gains, maxTorque, q0, Ts, obsInfo, actInfo)
%   sim(env, agent, simOpts)
%
%   The object takes the place of the network in the RL Agent block. The model, reset, reward and
%   logging are the same as for SAC. Input: the 35 observations of the model in its units. Output:
%   torques of J2, J3, J6, J7 as fractions of max_torque. The block adds them to U0, like the
%   commands of the network.
%
%   Law:
%     J2, J3   tau = -Kp*dq - Kd*qd                                  hold the pose q0
%     J6, J7   s   = filter 2 x tau of tilt*(dq - sin(angle))        wrist setpoint from a_eff
%              r   = s - (Kv*v_COM + Kx*(COM - COM_eq))              correction limited to maxWaveDeg
%              tau = Kp*(r - dq) - Kd*qd + FF*s
%     J6 controls the x axis of the vessel (100 mm side) and J7 the y axis (70 mm side).
%
%   Fields of gains: Kp, Kd (1x4: J2 J3 J6 J7), tau, maxTiltDeg, tilt (0 or 1), FF, Kv, Kx (1x2: J6 J7),
%   maxWaveDeg. S: Kp = Kd = 0. H: tilt = 0. T: tilt = 1. TS: T with Kv and Kx.
%
%   clearLawState resets the two filter states of each joint. A new object is created for every run.
%   replayLaw computes the same commands from the recorded observations. This checks that the block
%   called the controller exactly once per step.

    properties
        LawGains                    % gains, see above
        LawMaxTorque                % 1x4, N·m
        LawQ0                       % 1x4, rad
        LawTs = 0.01                % s
        LawState = zeros(2, 2)      % rows: filter stages, columns: J6, J7; rad
    end

    methods
        function obj = SloshBaselineAgent(gains, maxTorque, q0, Ts, obsInfo, actInfo)
            obj = obj@rl.agent.CustomAgent();
            if nargin == 0, return, end
            obj.LawGains = SloshBaselineAgent.rowGains(gains);
            obj.LawMaxTorque = reshape(double(maxTorque), 1, []);
            obj.LawQ0 = reshape(double(q0), 1, []);
            obj.LawTs = Ts;
            obj.ObservationInfo = obsInfo;
            obj.ActionInfo = actInfo;
            obj.SampleTime = -1;    % the RLWrapper subsystem sets the step, as for the M29-S agent
        end

        function clearLawState(obj)
            obj.LawState = zeros(2, 2);
        end
    end

    methods (Access = protected)
        function action = getActionImpl(obj, observation)
            [a, obj.LawState] = SloshBaselineAgent.controlLaw(observation, obj.LawState, ...
                obj.LawGains, obj.LawMaxTorque, obj.LawQ0, obj.LawTs);
            action = {a};
        end

        function action = getActionWithExplorationImpl(obj, observation)
            action = getActionImpl(obj, observation);
        end

        function action = learnImpl(~, ~) %#ok<STOUT>
            error('SloshBaselineAgent:NoTraining', 'This controller does not learn. Use sim instead of train.');
        end
    end

    methods (Static)
        function [a, s] = controlLaw(o, s, G, maxTorque, q0, Ts)
            % One step of the law. o: 35 observations, s: 2x2 filter state, a: 4x1, fractions of the limit.
            if iscell(o), o = o{1}; end
            o  = reshape(double(o), 1, []);
            maxTorque = reshape(double(maxTorque), 1, []);  % a column in kinova_params.m
            q0 = reshape(double(q0), 1, []);
            ae = 10*o(25:27);                           % a_eff in vessel axes, m/s^2, smoothed over 30 ms
            n  = sqrt(sum(ae.^2));
            if n < 0.1                                  % empty observation: a test call
                a = zeros(4, 1);
                return
            end
            dq  = atan2(o([1 4 7 10]), o([2 5 8 11])) - q0;     % J2 J3 J6 J7, rad
            qd  = 10*o([3 6 9 12]);                             % rad/s
            com = o(13:14).*[0.100 0.070]/2;                    % water COM, m
            v   = 0.2*o(16:17);                                 % COM velocity, m/s
            eq  = [0.100 0.070].^2/(12*0.068).*ae(1:2)/max(abs(ae(3)), 0.1);   % COM at equilibrium, m

            % Wrist setpoint: the rotation that aligns the vessel axis with a_eff.
            b = Ts/(G.tau + Ts);
            s(1, :) = s(1, :) + b*(G.tilt*(dq(3:4) - ae(1:2)/n) - s(1, :));
            s(2, :) = s(2, :) + b*(s(1, :) - s(2, :));
            maxTilt = G.maxTiltDeg*pi/180;
            ref = min(max(s(2, :), -maxTilt), maxTilt);

            % Wave correction: water velocity and COM displacement from the quasi-static equilibrium.
            maxWave = G.maxWaveDeg*pi/180;
            wave = min(max(G.Kv.*v + G.Kx.*(com - eq), -maxWave), maxWave);

            tq = -G.Kp.*dq - G.Kd.*qd;
            tq(3:4) = G.Kp(3:4).*(ref - wave - dq(3:4)) - G.Kd(3:4).*qd(3:4) + G.FF.*ref;
            a = reshape(min(max(tq./maxTorque, -1), 1), [], 1);
        end

        function U = replayLaw(O, G, maxTorque, q0, Ts)
            % Commands of the law from the recorded observations O (N x 35), starting from zero filter states.
            G = SloshBaselineAgent.rowGains(G);
            U = zeros(size(O, 1), 4);
            s = zeros(2, 2);
            for k = 1:size(O, 1)
                [a, s] = SloshBaselineAgent.controlLaw(O(k, :), s, G, maxTorque, q0, Ts);
                U(k, :) = a.';
            end
        end

        function G = rowGains(G)
            % Gains may be given as rows or columns; the law uses rows.
            names = fieldnames(G);
            for k = 1:numel(names)
                G.(names{k}) = reshape(double(G.(names{k})), 1, []);
            end
        end
    end
end
