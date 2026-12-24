function [m, c, I, cLiq, Fs, Ms, ok] = decodeFeedBox(y)
% Разбор 30 чисел feed.dat (BOX_V2_2-fix1, UDF_SHELL_IN_FEED 0).
% Вход — выход y блока FluentSimulinkInterface (30x1).
% Отдельный блок MATLAB Function между FluentSimulinkInterface и GVM.
m    = y(2);                   % масса для GVM: только вода, кг
c    = y(4:6);                 % COM для GVM, м, оси сосуда (начало — центр внутреннего дна)
cLiq = y(4:6);                 % COM воды для observation (без корпуса совпадает с c)
I    = [y(7)  y(10) y(12);     % тензор инерции для порта I блока GVM;
        y(10) y(8)  y(11);     % внедиагональные поля — уже элементы тензора,
        y(12) y(11) y(9)];     % знак не менять, vec2tensor не нужен
ok   = double(y(30) > 0);      % 1 — нагрузки достоверны (20 шагов CFD), 0 — нет
Fs   = y(23:25) * ok;          % сила плеска на сосуд, Н, оси сосуда
Ms   = y(26:28) * ok;          % момент плеска вокруг центра дна, Н·м
end
