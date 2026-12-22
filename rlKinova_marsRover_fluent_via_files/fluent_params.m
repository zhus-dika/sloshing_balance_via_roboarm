%% -------- VESSEL PARAMETERS (бокс, BOX_V2_2-fix1) --------
vessel.length = 0.100;          % внутр. размер по x сосуда (вперёд по ходу), м
vessel.width  = 0.070;          % внутр. размер по y, м
vessel.height = 0.100;          % внутр. высота, м
vessel.fill   = 0.068;          % уровень воды, м
vessel.mass        = 0.035;     % корпус, кг; в feed.dat НЕ входит
vessel.mass_liquid = 998.2*vessel.length*vessel.width*vessel.fill;   % 0.4751 кг

fluent0.m   = vessel.mass_liquid;              % только вода (UDF_SHELL_IN_FEED 0)
fluent0.com = [0 0 vessel.fill/2];             % 0.034 м над центром внутреннего дна
fluent0.I6  = vessel.mass_liquid/12 * ...
    [vessel.width^2 + vessel.fill^2, ...       % Ixx = 3.771e-4
     vessel.length^2 + vessel.fill^2, ...      % Iyy = 5.790e-4
     vessel.length^2 + vessel.width^2, ...     % Izz = 5.900e-4
     0, 0, 0];                                 % Ixy Iyz Ixz

feed0 = [ 0;                       % 1: time (ниже по схеме не используется)
          fluent0.m;               % 2: m_tot (= m_liq)
          vessel.mass_liquid;      % 3: m_liq
          fluent0.com(:);          % 4:6: COM воды в кадре сосуда
          fluent0.I6(:);           % 7:12: [Ixx Iyy Izz Ixy Iyz Ixz] относительно COM воды
          0;                       % 13: spill (в закрытом боксе всегда 0)
          zeros(3,1);              % 14:16: COM в мировом кадре (до первого обмена не нужен)
          zeros(6,1);              % 17:22: F_wall, M_wall (в Simscape не подавать)
          zeros(6,1);              % 23:28: F_slosh, M_slosh
          0;                       % 29: E_kin плеска
          0 ];                     % 30: n_load = 0 -> нагрузок ещё нет, ok = 0
%% ---------- Vessel parameters ----------
vessel.wall = 0.002;                         % толщина стенок, м
Lo = vessel.length + 2*vessel.wall;  Wo = vessel.width + 2*vessel.wall;  Ho = vessel.height + 2*vessel.wall;
Vi = vessel.length*vessel.width*vessel.height;
rho_sh = vessel.mass/(Lo*Wo*Ho - Vi);        % условная плотность стенок
mo = rho_sh*Lo*Wo*Ho;  mi = rho_sh*Vi;
vessel.shell_dims = [Lo Wo Ho];              % -> Dimensions
vessel.shell_I = [mo*(Wo^2+Ho^2) - mi*(vessel.width^2+vessel.height^2), ...
                  mo*(Lo^2+Ho^2) - mi*(vessel.length^2+vessel.height^2), ...
                  mo*(Lo^2+Wo^2) - mi*(vessel.length^2+vessel.width^2)] / 12;   % -> Moments of Inertia


%% ---------- Slosh parameters ----------
F_ast = 0.125;
M_ast = 0.011;