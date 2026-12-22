classdef SloshBaselineAgent < rl.agent.CustomAgent
%SLOSHBASELINEAGENT  Регуляторы S, H, T и TS для блока RL Agent (без обучения).
%
%   agent = SloshBaselineAgent(gains, maxTorque, q0, Ts, obsInfo, actInfo)
%   sim(env, agent, simOpts)
%
%   Объект ставится в блок RL Agent вместо сети. Модель, сброс, награда и запись те же, что у SAC.
%   Вход — 35 наблюдений модели в её единицах, выход — моменты J2, J3, J6, J7 в долях max_torque.
%   Блок прибавляет их к U0, как команды сети.
%
%   Закон:
%     J2, J3   tau = -Kp*dq - Kd*qd                                  держат позу q0
%     J6, J7   s   = фильтр 2 x tau от tilt*(dq - sin(угла))         уставка кисти по a_eff
%              r   = s - (Kv*v_COM + Kx*(COM - COM_eq))              поправка не больше maxWaveDeg
%              tau = Kp*(r - dq) - Kd*qd + FF*s
%     J6 отвечает за ось x сосуда (сторона 100 мм), J7 — за ось y (70 мм).
%
%   Поля gains: Kp, Kd (1x4: J2 J3 J6 J7), tau, maxTiltDeg, tilt (0 или 1), FF, Kv, Kx (1x2: J6 J7),
%   maxWaveDeg. S — Kp = Kd = 0, H — tilt = 0, T — tilt = 1, TS — T и Kv, Kx.
%
%   Два состояния фильтра на сустав обнуляет clearLawState. Объект создаётся заново на каждый прогон.
%   replayLaw считает те же команды по записанным наблюдениям: так проверяется, что блок вызвал
%   регулятор ровно один раз на шаг.

    properties
        LawGains                    % усиления, см. выше
        LawMaxTorque                % 1x4, Н·м
        LawQ0                       % 1x4, рад
        LawTs = 0.01                % с
        LawState = zeros(2, 2)      % строки — ступени фильтра, столбцы — J6, J7; рад
    end

    methods
        function obj = SloshBaselineAgent(gains, maxTorque, q0, Ts, obsInfo, actInfo)
            obj = obj@rl.agent.CustomAgent();
            if nargin == 0, return, end
            obj.LawGains = gains;
            obj.LawMaxTorque = reshape(double(maxTorque), 1, []);
            obj.LawQ0 = reshape(double(q0), 1, []);
            obj.LawTs = Ts;
            obj.ObservationInfo = obsInfo;
            obj.ActionInfo = actInfo;
            obj.SampleTime = -1;    % шаг задаёт подсистема RLWrapper, как у агента M29-S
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
            error('SloshBaselineAgent:NoTraining', 'Этот регулятор не обучается. Используйте sim, а не train.');
        end
    end

    methods (Static)
        function [a, s] = controlLaw(o, s, G, maxTorque, q0, Ts)
            % Один шаг закона. o — 35 наблюдений, s — состояние фильтра 2x2, a — 4x1 в долях предела.
            if iscell(o), o = o{1}; end
            o  = reshape(double(o), 1, []);
            ae = 10*o(25:27);                           % a_eff в осях сосуда, м/с^2, сглажен 30 мс
            n  = sqrt(sum(ae.^2));
            if n < 0.1                                  % пустое наблюдение: проверочный вызов
                a = zeros(4, 1);
                return
            end
            dq  = atan2(o([1 4 7 10]), o([2 5 8 11])) - q0;     % J2 J3 J6 J7, рад
            qd  = 10*o([3 6 9 12]);                             % рад/с
            com = o(13:14).*[0.100 0.070]/2;                    % COM воды, м
            v   = 0.2*o(16:17);                                 % скорость COM, м/с
            eq  = [0.100 0.070].^2/(12*0.068).*ae(1:2)/max(abs(ae(3)), 0.1);   % COM при спокойной воде, м

            % Уставка кисти: поворот, при котором ось сосуда идёт вдоль a_eff.
            b = Ts/(G.tau + Ts);
            s(1, :) = s(1, :) + b*(G.tilt*(dq(3:4) - ae(1:2)/n) - s(1, :));
            s(2, :) = s(2, :) + b*(s(1, :) - s(2, :));
            maxTilt = G.maxTiltDeg*pi/180;
            ref = min(max(s(2, :), -maxTilt), maxTilt);

            % Поправка на волну: скорость воды и отклонение COM от спокойного уровня.
            maxWave = G.maxWaveDeg*pi/180;
            wave = min(max(G.Kv.*v + G.Kx.*(com - eq), -maxWave), maxWave);

            tq = -G.Kp.*dq - G.Kd.*qd;
            tq(3:4) = G.Kp(3:4).*(ref - wave - dq(3:4)) - G.Kd(3:4).*qd(3:4) + G.FF.*ref;
            a = reshape(min(max(tq./maxTorque, -1), 1), [], 1);
        end

        function U = replayLaw(O, G, maxTorque, q0, Ts)
            % Команды закона по записанным наблюдениям O (N x 35), с нулевого состояния фильтра.
            U = zeros(size(O, 1), 4);
            s = zeros(2, 2);
            for k = 1:size(O, 1)
                [a, s] = SloshBaselineAgent.controlLaw(O(k, :), s, G, maxTorque, q0, Ts);
                U(k, :) = a.';
            end
        end
    end
end
