#!/usr/bin/env python3
"""Свободные колебания в BOX 100 × 70 × 100 мм, глубина 68 мм, наклон +3°.
Для записей от t = 0 с вертикальной g. CSV в СИ. Нужны numpy scipy matplotlib.
python3 analyze_decay_v2.py --scan .
python3 analyze_decay_v2.py Y_C1/decay_001.csv --axis y --check
python3 analyze_decay_v2.py Y_C1/decay_001.csv --axis y --g 3.71 --rho 998.2
Без --axis ось определяется по первой строке. Шаг и длительность при поиске
показаны для справки. Сетку, g и число итераций проверьте в журнале Fluent.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

L, W, H = .100, .070, .068  # H is the fill depth
HEADER = "time_s,mass_kg,cx_m,cy_m,cz_m"
# Same tolerance as compare_series.py, specific to the BOX +3° initialization.
START_TOL_MM = 0.02
START_MM = {"x": (0.641851, 0.0), "y": (0.0, 0.314302)}


def initial_axis(t0, x0, y0):
    """Use raw coordinates in mm before any scaling, centering or fitting."""
    if abs(t0) > 1.e-9:
        return "?"
    for axis, (cx, cy) in START_MM.items():
        if max(abs(x0 - cx), abs(y0 - cy)) <= START_TOL_MM:
            return axis
    return "?"


def describe(t0, x0, y0):
    return f"t0={t0:g} s   cx0={x0:+.6f} mm   cy0={y0:+.6f} mm"


def verify_axis(t0, x0, y0, requested):
    detected = initial_axis(t0, x0, y0)
    print(f"{detected.upper()}   {describe(t0, x0, y0)}", flush=True)
    if detected == "?":
        raise ValueError("Не удалось установить ось. Проверьте t=0, заливку +3° и исходный файл BOX.")
    if requested not in ("auto", detected):
        raise ValueError(f"Задана ось {requested.upper()}, начальный наклон по {detected.upper()}. "
                         f"Для {requested.upper()} нужен другой CSV. Проверьте --scan .")
    return detected


def preview(path):
    """Read the initial row even when Fluent has not taken a single step."""
    with path.open(encoding="utf-8-sig") as f:
        if f.readline().strip().replace(" ", "") != HEADER:
            return None
        first = f.readline().strip()
        fields = [float(s) for s in first.split(",")]
        if len(fields) != 5 or not np.isfinite(fields).all():
            raise ValueError("Проверьте первую строку данных.")
        t0, _, x0, y0, _ = fields
        second = next((line.strip() for line in f if line.strip()), None)
        timing = ""
        if second:
            last = second
            for line in f:
                if line.strip():
                    last = line
            dt = float(second.split(",")[0]) - t0
            end = float(last.split(",")[0])
            timing = f"dt={dt:g} s   end={end:g} s"
        else:
            timing = "только начальная строка"
    return t0, x0*1000, y0*1000, timing


def scan(root):
    if not root.is_dir():
        raise ValueError(f"Каталог не найден — {root}")
    count = {"x": 0, "y": 0, "?": 0}
    for path in sorted(root.rglob("*.csv")):
        try:
            data = preview(path)
            if data is None:
                continue
            t0, x0, y0, timing = data
            axis = initial_axis(t0, x0, y0)
            count[axis] += 1
            print(f"{axis.upper()}   {describe(t0, x0, y0)}   {timing}   {path}")
        except (OSError, ValueError) as err:
            print(f"Пропуск {path} — {err}")
    print(f"По начальной заливке   X={count['x']}   Y={count['y']}   неопределённых={count['?']}")
    print("Для Y_C1 проверьте Y, dt=0.001 s, end≈10 s и настройки Fluent.")


def read_data(path):
    with path.open(encoding="utf-8-sig") as inp:
        if inp.readline().strip().replace(" ", "") != HEADER:
            raise ValueError("Ожидается заголовок " + HEADER)
        data = np.loadtxt(inp, delimiter=",", ndmin=2)
    if data.shape[1] != 5 or len(data) < 20 or not np.isfinite(data).all():
        raise ValueError("Нужны хотя бы 20 строк по 5 конечных чисел.")
    t, m, x, y, z = data.T
    if np.any(m <= 0) or np.max(abs(x)) > L/2 or np.max(abs(y)) > W/2 or np.any((z < 0) | (z > .100)):
        raise ValueError("Проверьте массу, координаты центра масс и единицы СИ.")
    steps = np.diff(t)
    if np.any(steps <= 0) or not np.allclose(steps, np.median(steps), rtol=.005, atol=1.e-9):
        raise ValueError("Время должно расти с постоянным шагом. Проверьте пропуски и повторы.")
    return t, m, x*1000, y*1000


def fit(t, y):
    """Estimate the dominant mode from the data alone. y in mm, t in s."""
    u = t-t[0]
    span = u[-1]
    dt = span/(len(t)-1)
    scale = np.std(y)
    if scale < 1.e-10:
        raise ValueError("Нет заметного сигнала COM. Проверьте ось и начальные условия.")
    q = (y-y.mean())/scale
    nfft = 2 ** int(np.ceil(np.log2(8*len(y))))
    spectrum = np.abs(np.fft.rfft(q*np.hanning(len(y)), nfft))
    f_seed = (1 + np.argmax(spectrum[1:])) / (nfft*dt)
    if f_seed*span < 2.5 or f_seed*dt > 0.125:
        raise ValueError("Недостаточно периодов или слишком мало точек за период.")
    w = 2*np.pi*f_seed*u
    a, b = np.linalg.lstsq(np.column_stack((np.cos(w),np.sin(w))), q, rcond=None)[0]

    def model(p):
        freq, beta, shift, c, s = p
        phase = 2*np.pi*freq*u
        return shift + np.exp(-beta*u)*(c*np.cos(phase) + s*np.sin(phase))

    # Symmetric bounds prevent exponential overflow while permitting growth.
    limit = 20/span
    inf = np.inf
    result = least_squares(lambda p: model(p)-q, [f_seed, 0., 0., a, b],
                           bounds=([0., -limit, -inf, -inf, -inf],
                                   [.5/dt, limit, inf, inf, inf]), x_scale="jac")
    if not result.success:
        raise ValueError("Подбор параметров не сошёлся.")
    fd, beta, shift, c, s = result.x
    wn = np.hypot(2*np.pi*fd, beta)
    fitted = y.mean() + scale*model(result.x)
    rmse = np.sqrt(np.mean((y-fitted)**2))
    r2 = 1-(rmse/scale)**2
    flags = []
    if fd*span < 5: flags.append("short_window")
    if beta <= 0: flags.append("no_decay_or_growth")
    if abs(beta) > .999*limit: flags.append("fit_at_bound")
    if r2 < .95: flags.append("check_residuals")
    return dict(fd_Hz=fd, fn_Hz=wn/(2*np.pi), beta_per_s=beta, zeta=beta/wn,
                offset_mm=y.mean()+shift*scale, amplitude_start_mm=scale*np.hypot(c,s),
                RMSE_mm=rmse, R2=r2, cycles=fd*span, flags="|".join(flags) or "ok"), fitted


def analyze(path, axis, g, rho):
    if not (0 < g < np.inf and 0 < rho < np.inf):
        raise ValueError("Нужны положительные конечные значения g и плотности.")
    t, m, x, y = read_data(path)
    axis = verify_axis(t[0], x[0], y[0], axis)
    q, cross, d = (x,y,L) if axis == "x" else (y,x,W)
    if np.std(q) <= np.std(cross):
        raise ValueError("Преобладает поперечное движение. Проверьте запись и начальные условия.")
    k = np.pi/d
    f_ref = np.sqrt(g*k*np.tanh(k*H))/(2*np.pi)
    m_ref = rho*L*W*H
    drift = (m/m[0]-1)*100
    dt = np.median(np.diff(t))
    meta = dict(run=path.parent.name, source=path.name, axis=axis, g_m_s2=g,
                rho_kg_m3=rho, depth_m=H, span_m=d, sampling_s=dt,
                f_theory_Hz=f_ref, m_ref_kg=m_ref, m_first_kg=m[0],
                m_first_error_pct=100*(m[0]/m_ref-1), m_end_drift_pct=drift[-1],
                m_max_abs_drift_pct=max(abs(drift)), cross_rms_mm=np.sqrt(np.mean(cross**2)),
                com_first_mm=q[0])
    print(f"m(first) = {m[0]:.9g} kg, nominal = {m_ref:.9g} kg, max drift = {max(abs(drift)):.4g}%")
    if (t[-1]-t[0])*f_ref < 3:
        raise ValueError("Запись короче трёх ожидаемых периодов. Для оценки затухания запишите 10 с.")
    split = len(t)//2
    rows = []
    for label, sl in [("full",slice(None)), ("early",slice(0,split)), ("late",slice(split,None))]:
        row = dict(window=label, start_s=t[sl][0], end_s=t[sl][-1], **meta)
        try:
            fitdata, pred = fit(t[sl], q[sl])
            if label == "full":
                fitted = pred
            row.update(fitdata)
            row["fn_error_pct"] = 100*(row["fn_Hz"]/f_ref-1)
            if abs(row["fn_error_pct"]) > 10:
                row["flags"] = row["flags"].replace("ok","").strip("|")
                row["flags"] = (row["flags"]+"|check_mode").strip("|")
            print(f"{label:5}  f_d={row['fd_Hz']:.5f} Hz  f_n={row['fn_Hz']:.5f} Hz  "
                  f"error={row['fn_error_pct']:+.3f}%  zeta={row['zeta']:.6f}  "
                  f"R2={row['R2']:.5f}  {row['flags']}")
        except ValueError as err:
            if label == "full":
                raise
            row["flags"] = "fit_unavailable"
            print(label, err)
        rows.append(row)

    summary = path.with_name(path.stem+"_"+axis+"_summary.csv")
    with summary.open("w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    f = rows[0]
    fig, axs = plt.subplots(3,1,figsize=(11,6.5),sharex=True,
                            gridspec_kw={"height_ratios":[2.2,1,1]},constrained_layout=True)
    fig.suptitle(f"BOX  /  {axis.upper()} free decay     g = {g:g} m/s²     "
                 f"fₙ = {f['fn_Hz']:.4f} Hz     theory = {f_ref:.4f} Hz     "
                 f"ζ = {f['zeta']:.5f}     R² = {f['R2']:.4f}", fontsize=13)
    axs[0].plot(t,q,color="#006984",lw=1.7,label="Water COM")
    axs[0].plot(t,fitted,"--",color="#d06526",lw=1.25,label="Single-mode fit")
    axs[0].legend(ncol=2,loc="upper right",fontsize=9)
    axs[0].set_ylabel(f"COM {axis} (mm)")
    axs[1].plot(t,q-fitted,color="#006984",lw=.95)
    axs[1].set_ylabel("Residual (mm)")
    axs[2].plot(t,drift*1e4,color="#415c82",lw=.95)
    axs[2].set_ylabel("Mass drift (ppm)")
    axs[2].set_xlabel("Flow time (s)")
    for ax in axs:
        ax.grid(color="#deebee")
        ax.set_axisbelow(True)
        ax.set_xlim(t[0],t[-1])
        ax.axvline(t[split],color="#83939c",lw=.8,ls=":")
        ax.spines[["right","top"]].set_visible(False)
    fig.savefig(path.with_name(path.stem+"_"+axis+"_fit.png"),dpi=165)
    plt.close(fig)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv",type=Path,nargs="?")
    parser.add_argument("--axis",choices=["x","y","auto"],default="auto",type=str.lower)
    parser.add_argument("--scan",type=Path,metavar="DIR",help="Найти CSV по начальной заливке во всех подпапках.")
    parser.add_argument("--check",action="store_true",help="Проверить начальную заливку без подбора параметров.")
    parser.add_argument("--g",type=float,default=3.71)
    parser.add_argument("--rho",type=float,default=998.2)
    args = parser.parse_args()
    try:
        if args.scan is not None:
            if args.csv or args.check or args.axis != "auto":
                parser.error("Для поиска используйте только --scan и путь к папке.")
            scan(args.scan)
        elif args.csv is None:
            parser.error("Укажите файл CSV или --scan и путь к папке.")
        elif args.check:
            info = preview(args.csv)
            if info is None:
                raise ValueError("Ожидается заголовок " + HEADER)
            verify_axis(*info[:3], args.axis)
            print(info[3])
        else:
            analyze(args.csv,args.axis,args.g,args.rho)
    except (OSError,ValueError,np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
