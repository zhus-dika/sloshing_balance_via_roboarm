% This Script creates variables in the base workspace for
% rlKinovaBallbalance.slx

% Copyright 2021-2022, The MathWorks, Inc.
% --------  время старта fluent -------- 
fluentStartTime = 10;

% --------  время старта RL-агента -------- 
rlStartTime = 0;
rlTimeStep = 0.01;
rlEpisodeFinalTime = 30;
liquidModel = 2; 
sloshP = sloshParams();
%% -------- KINOVA ARM PARAMETERS --------

% Initial joint angles
R1_q0 = 0;
R2_q0 = deg2rad(20);
R3_q0 = 0;
R4_q0 = deg2rad(135);
R5_q0 = 0;
R6_q0 = deg2rad(-65);
R7_q0 = deg2rad(-90);

% Initial gripper angle
gAngle0 = 35;

% Max torque limit
%max_torque = [1.6; 0.6; 0.9; 0.5];   % [J2 J3 J6 J7] Н·м model 17v1
%max_torque = [1.6; 0.6; 0.45; 0.25];  % [J2 J3 J6 J7] Н·м model M18
max_torque = [0.5; 0.1; 0.45; 0.25];  % [J2 J3 J6 J7] Н·м models M21, M23
% Прогон «только пружины» (a ≡ 0) без правки модели: после этого скрипта
% выполнить max_torque = 1e-6*max_torque;  (входы 33–36 делятся на тот же max_torque)

max_torque_PD = [2.5; 0.6; 0.6; 0.3]; 
robot_opacity = 1;
max_angular_vel = 2.0;
max_linear_vel = 0.6;
max_dCOM = 10;
% gravity
g = 3.71;

%% -------- Гравитационная компенсация на старт позы --------------------
% U0 = [-5.75, 0.10, -1.3, 0.0]; % log mean (до M23)
U0 = [-5.675, 0.076, -1.482, 0.0]; % M23: log mean + поправка PD (скоуп 18.10); тот же U0 задаёт kinovaResetFcn
% abs_max_torque_U = [6, 0.70, 2.12, 0.505];

%% -------- Пружины и демпферы в суставах (M23) --------------------
% Internal Mechanics блоков Actuator2/3/6/7: tau = -K_spring*(q - R*_q0) - B_spring*qdot.
% Равновесие пружин = рабочая поза R2_q0, R3_q0, R6_q0, R7_q0, поэтому U0 не меняется.
% Порядок [J2 J3 J6 J7], как у max_torque. B_spring — полное демпфирование сустава.
K_spring = [25; 10; 2.5; 1.0];    % Н·м/рад
B_spring = [8; 2.9; 1.0; 0.15];   % Н·м·с/рад
% Связанная модель руки по .slx M23: моды 0.38 Гц (J6 с J2), ζ 0.73, и 0.64 Гц (J3 с J7), ζ 0.65,
% остальные апериодические; ход агента при max_torque — J2 1.4°, J3 0.5°, J6 11°, J7 18°.
% Без пружин, как в M21: K_spring = zeros(4,1); B_spring = [0.5; 0.15; 0.18; 0.09];

%% -------- GLASS PLATE PARAMETERS --------

plate.length = 0.25;     % m, radius of plate
plate.width  = 0.25;     % m, radius of plate
plate.thickness = 0.005;                    % m, thicknes of plate
plate.mass = 0.2;                        % m, mass of plate

w = plate.width;
h = plate.length;
d = plate.thickness;
plate.moi = 1/12 * plate.mass * [(h^2+d^2), (w^2+d^2), (w^2+h^2)];     % kgm^4, moment of inertia of plate
%% -------- CAD GEOMETRY VISUALIZATION --------
% Needs installation of Robotics System Toolbox Robot Library Data.
% https://www.mathworks.com/matlabcentral/fileexchange/98714-robotics-system-toolbox-robot-library-data

addons = matlab.addons.installedAddons;
spkgInstalled = ismember("RO_Robot_Lib",addons.Identifier);

if spkgInstalled
    spkgroot = matlabshared.supportpkg.getSupportPackageRoot;
    meshPath = fullfile(spkgroot,'toolbox','robotics','supportpackages', ...
        'robotlibrary','Robots','kortex_v12_description','arms', ...
        'gen3','7dof','meshes');
    addpath(meshPath);
end