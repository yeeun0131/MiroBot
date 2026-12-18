"""
plot.py — capture.py 가 저장한 측정 CSV → 그래프(PNG) + 통계표(summary.md)

    python plot.py data/*.csv               # plots/ 폴더에 PNG, plots/summary.md 에 표
    python plot.py data/track_*.csv --out plots/gain_compare

파일 이름 앞부분(info, loop, deadband, sweep, step, track_ffpd …)으로 종류를 알아낸다.
같은 종류를 여러 개 주면 겹쳐 그린다 (예: sweep 5 kHz vs 20 kHz, track FF+PD vs PD vs FF vs P).
"""
import argparse
import glob
import math
import pathlib
import sys

try:
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit("numpy/matplotlib 이 없어요:  pip install -r requirements.txt")

KINDS = ["loop_hist", "loop", "info", "deadband", "sweep", "step",
         "track_ffpd", "track_pd", "track_ff", "track_p",
         "repeat_cell", "repeat_turn", "sonar", "ticks_rev", "maze_run", "maze_map", "maze_trace"]
TRACK_LABEL = {"track_ffpd": "FF + PD", "track_pd": "PD only", "track_ff": "FF only", "track_p": "P only"}

summary = []          # summary.md 에 쓸 줄


def md(*lines):
    for s in lines:
        print(s)
        summary.append(s)


def kind_of(path):
    stem = pathlib.Path(path).stem
    for k in KINDS:                           # 긴 이름부터 (loop_hist 가 loop 보다 먼저)
        if stem == k or stem.startswith(k + "_"):
            return k
    return None


def read(path):
    meta, header, rows = {}, None, []
    for line in open(path, encoding="utf-8"):
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            if "=" in line:
                k, v = line[1:].split("=", 1)
                meta[k.strip()] = v.strip()
            continue
        if header is None:
            header = line.split(",")
            continue
        rows.append(line.split(","))
    cols = {}
    for i, h in enumerate(header or []):
        vals = [r[i] if i < len(r) else "" for r in rows]
        try:
            cols[h] = np.array([float(v) for v in vals])
        except ValueError:
            cols[h] = np.array(vals)
    return meta, cols


def cpm(meta):                                # 엔코더 카운트 / mm
    return float(meta.get("enc_counts_per_mm_x100", 1880)) / 100.0


def ms(x):
    return f"{np.mean(x):.1f} ± {np.std(x, ddof=1) if len(x) > 1 else 0:.1f}"


def save(fig, out, name):
    p = out / f"{name}.png"
    fig.tight_layout()
    fig.savefig(p, dpi=150)
    plt.close(fig)
    md(f"![{name}]({p.name})", "")


# ---------------------------------------------------------------- 종류별
def do_info(files, out):
    meta, c = read(files[-1])
    md("## 이론값 (INFO)", "", "| 항목 | 값 |", "|---|---|")
    for k, v in zip(c["key"], c["value"]):
        k = str(k); v = float(v)
        if k.endswith("_x10"):
            k, v = k[:-4], v / 10
        elif k.endswith("_x100"):
            k, v = k[:-5], v / 100
        md(f"| {k} | {v:g} |")
    md("")


def do_loop(files, out):
    meta, c = read(files[-1])
    ctrl_us = float(meta.get("ctrl_period_us", 2000))
    md("## 제어 루프 실행 시간 (DWT, 100 MHz → 10 ns)", "",
       "| 구간 | 횟수 | 평균 µs | 최대 µs | 부하 (평균/주기) |", "|---|---|---|---|---|")
    for w, n, a, mx in zip(c["what"], c["n"], c["avg_ns"], c["max_ns"]):
        period = 1000.0 if str(w).startswith("isr") else ctrl_us
        md(f"| {w} | {int(n)} | {a/1000:.2f} | {mx/1000:.2f} | {a/1000/period*100:.2f} % |")
    md("", "isr = 1 ms 틱 콜백 전체 (엔코더+초음파+버튼+제어), ctrl = 제어 계산만 (2 ms마다).", "")


def do_loop_hist(files, out):
    meta, c = read(files[-1])
    fig, ax = plt.subplots(figsize=(8, 4))
    b = c["bin_us"]
    for k, col in [("isr_idle", "tab:gray"), ("isr_moving", "tab:blue"), ("ctrl_moving", "tab:orange")]:
        if k in c:
            ax.bar(b + {"isr_idle": -0.3, "isr_moving": 0, "ctrl_moving": 0.3}[k], c[k], width=0.3, label=k, color=col)
    ax.set_yscale("log"); ax.set_xlabel("execution time (µs, 1 µs bins; last bin = 63+)"); ax.set_ylabel("count")
    nz = np.nonzero(sum(c[k] for k in c if k != "bin_us"))[0]
    if len(nz):
        ax.set_xlim(-1, nz[-1] + 2)
    ax.legend(); ax.set_title("1 ms ISR / control step execution time")
    save(fig, out, "loop_hist")


def do_deadband(files, out, duty_min):
    meta, c = read(files[-1])
    md(f"## 정지마찰 (deadband)  PWM {meta.get('pwm_khz')} kHz", "",
       "| 바퀴 | 방향 | 출발 duty (정지마찰) | 멈춤 duty (운동마찰) |", "|---|---|---|---|")
    labels, st, sp, est, esp = [], [], [], [], []
    for w in ["L", "R"]:
        for d in [1, -1]:
            m = (c["wheel"] == w) & (c["dir"] == d) & (c["start_duty"] >= 0)
            if not m.any():
                continue
            md(f"| {w} | {'앞' if d > 0 else '뒤'} | {ms(c['start_duty'][m])} | {ms(c['stop_duty'][m])} |")
            labels.append(f"{w}{'+' if d > 0 else '-'}")
            st.append(c["start_duty"][m].mean()); est.append(c["start_duty"][m].std())
            sp.append(c["stop_duty"][m].mean()); esp.append(c["stop_duty"][m].std())
    md("", f"코드의 바닥값 DUTY_MIN = {duty_min}", "")
    x = np.arange(len(labels))
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.bar(x - 0.2, st, 0.4, yerr=est, capsize=4, label="start (static)")
    ax.bar(x + 0.2, sp, 0.4, yerr=esp, capsize=4, label="stop (kinetic)")
    ax.axhline(duty_min, ls="--", color="k", label=f"DUTY_MIN {duty_min}")
    ax.set_xticks(x, labels); ax.set_ylabel("duty (0-999)"); ax.legend()
    ax.set_title(f"Deadband (wheels lifted, PWM {meta.get('pwm_khz')} kHz)")
    save(fig, out, f"deadband_{meta.get('pwm_khz')}k")


def do_sweep(files, out):
    fig, ax = plt.subplots(figsize=(8, 5))
    md("## duty → 속도 (바퀴 띄움)", "",
       "| PWM | 바퀴 | 기울기 mm/s per duty | 출발 duty (절편) | 1/기울기 = KFF 후보 | 최고 속도 mm/s |",
       "|---|---|---|---|---|---|")
    for f in files:
        meta, c = read(f)
        k = meta.get("pwm_khz", "?")
        d = c["duty"]
        for w, col in [("l", "tab:blue"), ("r", "tab:red")]:
            v = c[f"v{w}_x10"] / 10
            ls = "-" if k == "5" else "--"
            ax.plot(d, v, ls, marker=".", color=col, label=f"{w.upper()} {k} kHz")
            m = (d > 0) & (v > 10)
            if m.sum() >= 3:
                a, b = np.polyfit(d[m], v[m], 1)
                md(f"| {k} kHz | {w.upper()} | {a:.3f} | {-b/a:.0f} | {1/a:.2f} | {v.max():.0f} |")
    ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
    ax.set_xlabel("duty"); ax.set_ylabel("steady speed (mm/s)"); ax.legend(); ax.grid(alpha=0.3)
    ax.set_title("Motor characteristic: duty → speed")
    md("", "KFF(코드 2.2)는 '목표 속도 1 mm/s 당 duty'. 기울기의 역수와 비교. 절편은 DUTY_MIN 근거.", "")
    save(fig, out, "sweep")


def do_step(files, out):
    fig, ax = plt.subplots(figsize=(8, 5))
    md("## 계단 응답 (바퀴 띄움, 열린 루프)", "",
       "| duty | 바퀴 | 정상 속도 mm/s | 지연 (5 %) ms | 시정수 τ (63 %) ms |", "|---|---|---|---|---|")
    for f in files:
        meta, c = read(f)
        k = cpm(meta)
        t = c["t_ms"]
        for w, col in [("l", "tab:blue"), ("r", "tab:red")]:
            pos = c[f"enc_{w}"] / k
            v = np.gradient(pos, t) * 1000.0                      # mm/s
            v = np.convolve(v, np.ones(9) / 9, mode="same")      # 9 ms 이동평균
            vss = v[(t >= 800) & (t < 1100)].mean()
            on = t >= 100
            def first(th):
                idx = np.nonzero(on & (v >= th * vss))[0]
                return t[idx[0]] - 100 if len(idx) else float("nan")
            md(f"| {meta.get('duty')} | {w.upper()} | {vss:.0f} | {first(0.05):.0f} | {first(0.632):.0f} |")
            ax.plot(t, v, color=col, alpha=0.4 + 0.2 * files.index(f), label=f"{w.upper()} duty {meta.get('duty')}")
    ax.axvline(100, color="k", ls=":"); ax.axvline(1100, color="k", ls=":")
    ax.set_xlabel("t (ms)"); ax.set_ylabel("speed (mm/s)"); ax.legend(fontsize=8); ax.grid(alpha=0.3)
    ax.set_title("Step response (duty step at 100 ms, off at 1100 ms)")
    md("", "1차 모델 v(s)/u(s) = K/(τs+1) 의 τ. 제어 주기 2 ms 가 τ 보다 충분히 짧은지 확인.", "")
    save(fig, out, "step")


def track_stats(meta, c):
    r = {}
    for w in ["l", "r"]:
        ref, pos = c[f"ref_{w}_x10"] / 10, c[f"pos_{w}_x10"] / 10
        vref, vel = c[f"vref_{w}_x10"] / 10, c[f"vel_{w}_x10"] / 10
        e = ref - pos
        moving = np.abs(vref) > 1
        r[w] = dict(rms=np.sqrt(np.mean(e[moving] ** 2)) if moving.any() else float("nan"),
                    emax=np.max(np.abs(e)), efin=e[-1],
                    over=np.max(pos) - float(meta.get("dist_mm", 250)),
                    vmax=np.max(vel))
    return r


def do_track(files, out):
    md("## 제어 추종 (한 칸 250 mm, 바닥)", "",
       "| 제어 | 바퀴 | 주행 중 RMS 오차 mm | 최대 오차 mm | 끝 오차 mm | 오버슈트 mm | 결과 |",
       "|---|---|---|---|---|---|---|")
    figc, axc = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for f in files:
        meta, c = read(f)
        name = TRACK_LABEL.get(kind_of(f), kind_of(f))
        st = track_stats(meta, c)
        for w in ["l", "r"]:
            s = st[w]
            md(f"| {name} | {w.upper()} | {s['rms']:.2f} | {s['emax']:.2f} | {s['efin']:.2f} | {s['over']:.2f} | {meta.get('result')} |")
        t = c["t_ms"]
        # 파일 하나: 위치 / 속도 / 오차 / duty
        fig, ax = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
        for w, col in [("l", "tab:blue"), ("r", "tab:red")]:
            ax[0].plot(t, c[f"ref_{w}_x10"] / 10, "k--", lw=1)
            ax[0].plot(t, c[f"pos_{w}_x10"] / 10, color=col, label=w.upper())
            ax[1].plot(t, c[f"vref_{w}_x10"] / 10, "k--", lw=1)
            ax[1].plot(t, c[f"vel_{w}_x10"] / 10, color=col, alpha=0.7)
            ax[2].plot(t, (c[f"ref_{w}_x10"] - c[f"pos_{w}_x10"]) / 10, color=col)
            ax[3].plot(t, c[f"duty_{w}"], color=col)
        ax[0].set_ylabel("pos (mm)"); ax[0].legend(); ax[1].set_ylabel("speed (mm/s)")
        ax[2].set_ylabel("error (mm)"); ax[3].set_ylabel("duty"); ax[3].set_xlabel("t (ms)")
        for a in ax:
            a.grid(alpha=0.3)
        ax[0].set_title(f"Tracking: {name} (dashed = target)")
        save(fig, out, pathlib.Path(f).stem)
        axc[0].plot(t, (c["ref_l_x10"] - c["pos_l_x10"]) / 10, label=name)
        axc[1].plot(t, c["vel_l_x10"] / 10, label=name)
        if f is files[0]:
            axc[1].plot(t, c["vref_l_x10"] / 10, "k--", lw=1, label="target")
    axc[0].set_ylabel("left error (mm)"); axc[1].set_ylabel("left speed (mm/s)"); axc[1].set_xlabel("t (ms)")
    for a in axc:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    axc[0].set_title("Controller comparison (left wheel)")
    md("")
    save(figc, out, "track_compare")


def do_repeat_cell(files, out):
    meta, c = read(files[-1])
    k = cpm(meta)
    theory = 250 * k
    md("## 한 칸 반복 정밀도 (x10)", "", f"이론 틱 = 250 mm × {k:.2f} = **{theory:.0f}**", "",
       "| 방향 | 왼 틱 | 오른 틱 | 엔코더 거리 mm | 왼-오른 차 |", "|---|---|---|---|---|")
    for d in [1, -1]:
        m = c["dir"] == d
        md(f"| {'앞' if d > 0 else '뒤'} | {ms(np.abs(c['ticks_l'][m]))} | {ms(np.abs(c['ticks_r'][m]))} | "
           f"{ms(np.abs(c['enc_mm_x10'][m]) / 10)} | {ms(np.abs(c['ticks_l'][m]) - np.abs(c['ticks_r'][m]))} |")
    md("", "자로 잰 마지막 위치 오차(출발 표시 기준)를 같이 적으면 '엔코더 vs 실제' 비교가 됨.", "")
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.hist(np.abs(c["ticks_l"]), bins=10, alpha=0.6, label="L")
    ax.hist(np.abs(c["ticks_r"]), bins=10, alpha=0.6, label="R")
    ax.axvline(theory, color="k", ls="--", label="theory")
    ax.set_xlabel("ticks per cell"); ax.legend(); ax.set_title("1 cell repeatability")
    save(fig, out, "repeat_cell")


def do_repeat_turn(files, out):
    meta, c = read(files[-1])
    k = cpm(meta)
    track = float(meta.get("track_mm_x10", 1340)) / 10
    theory = math.pi * track / 4 * k
    md("## 90° 회전 반복 (x12 = 3바퀴)", "", f"이론 틱 = π × {track:.1f} / 4 × {k:.2f} = **{theory:.0f}**", "",
       f"| 왼 틱 | 오른 틱 |", "|---|---|", f"| {ms(np.abs(c['ticks_l']))} | {ms(np.abs(c['ticks_r']))} |", "",
       "끝난 방향 오차(°)를 손으로 재서 12로 나누면 한 번 회전 오차. "
       "틱은 맞는데 방향이 틀리면 = 바퀴 미끄러짐/실제 트랙 폭 차이.", "")


def do_sonar(files, out):
    md("## 초음파 (필터 전 raw vs 중앙값 filt)", "",
       "| 파일 | 센서 | raw 평균 ± σ | filt 평균 ± σ | 무응답 raw/filt |", "|---|---|---|---|---|")
    for f in files:
        meta, c = read(f)
        fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
        for i, s in enumerate("FLR"):
            m = c["sensor"] == s
            raw, filt, t = c["raw_mm"][m], c["filt_mm"][m], c["t_ms"][m]
            rv, fv = raw[raw >= 0], filt[filt >= 0]
            if len(rv) and len(fv):
                md(f"| {pathlib.Path(f).stem} | {s} | {ms(rv)} | {ms(fv)} | {np.sum(raw < 0)}/{np.sum(filt < 0)} |")
            ax[i].plot(t, raw, ".", alpha=0.5, label="raw")
            ax[i].plot(t, filt, "-", label="median3")
            ax[i].set_ylabel(f"{s} (mm)"); ax[i].grid(alpha=0.3)
        ax[0].legend(); ax[2].set_xlabel("t (ms)"); ax[0].set_title(pathlib.Path(f).stem)
        save(fig, out, pathlib.Path(f).stem)
    md("", "파일 이름 tag 에 실제 거리(자로 잰 값)를 넣으면 오차 = 평균 - 실제.", "")


def do_ticks_rev(files, out):
    meta, c = read(files[-1])
    v = {str(k): float(x) for k, x in zip(c["key"], c["value"])}
    md("## 바퀴 한 바퀴 틱", "",
       f"- 한 바퀴 카운트: **{v['counts_per_rev_x10']/10:.1f}**",
       f"- 기어비 (= 카운트 / 28): **{v['gear_ratio_x100']/100:.1f} : 1**",
       f"- 실제(유효) 바퀴 지름 = 한 바퀴 카운트 / (cnt/mm) / π: **{v['effective_wheel_diameter_mm_x10']/10:.1f} mm** (부품 45 mm)", "")


# ---------------------------------------------------------------- RUN MAZE
PHASE_COL = {"explore": "tab:blue", "return": "tab:green", "fast": "tab:red"}


def do_maze(groups, out):
    """maze_run / maze_map / maze_trace 를 #ms (주행 시작 시각) 로 짝지어 주행마다 그림 + 표"""
    runs = {}
    for kind in ["maze_run", "maze_map", "maze_trace"]:
        for f in groups.get(kind, []):
            meta, c = read(f)
            key = (float(meta.get("ms", 0) or 0), 1 if meta.get("part") == "fast" else 0, meta.get("ms", f))
            runs.setdefault(key, {})[kind] = (meta, c, f)
    md("## RUN MAZE 주행", "",
       "| 주행 | 결과 | 전체 s | 탐색+복귀 s | 탐색/복귀/최단 칸 | 회전 | 에러 | 위치 오차 max/RMS mm | ISR 평균/최대 µs | 제어 평균/최대 µs |",
       "|---|---|---|---|---|---|---|---|---|---|")
    for i, (key, r) in enumerate(sorted(runs.items(), key=lambda kv: kv[0][:2])):
        part = next((v[0].get("part") for v in r.values() if v[0].get("part")), "")
        name = f"maze_{i + 1}" + (f"_{part}" if part else "")
        if "maze_run" in r:
            m, c, f = r["maze_run"]
            g = lambda k, d=0: float(m.get(k, d))
            md(f"| {name} | {m.get('result')} | {g('total_ms')/1000:.1f} | {g('explore_return_ms')/1000:.1f} | "
               f"{m.get('explore_cells')}/{m.get('return_cells')}/{m.get('fast_cells')} | {m.get('turns')} | {m.get('motion_errors')} | "
               f"{g('err_max_mm_x10')/10:.1f} / {g('err_rms_mm_x10')/10:.2f} | {g('isr_avg_ns')/1000:.1f} / {g('isr_max_ns')/1000:.1f} | "
               f"{g('ctrl_avg_ns')/1000:.1f} / {g('ctrl_max_ns')/1000:.1f} |")
        # ---- 지도 + 경로
        fig, ax = plt.subplots(figsize=(6, 6))
        W = H = 4
        if "maze_map" in r:
            mm_, cm, _ = r["maze_map"]
            W = int(cm["x"].max()) + 1; H = int(cm["y"].max()) + 1
            for j in range(len(cm["x"])):
                x, y = cm["x"][j], cm["y"][j]
                if cm["visited"][j]:
                    ax.add_patch(plt.Rectangle((x, y), 1, 1, color="0.92", zorder=0))
                for d, (x0, y0, x1, y1) in {"n": (x, y + 1, x + 1, y + 1), "e": (x + 1, y, x + 1, y + 1),
                                             "s": (x, y, x + 1, y), "w": (x, y, x, y + 1)}.items():
                    if cm[f"wall_{d}"][j]:
                        ax.plot([x0, x1], [y0, y1], "k-", lw=4, solid_capstyle="round")
                    elif not cm[f"known_{d}"][j]:
                        ax.plot([x0, x1], [y0, y1], ":", color="0.7", lw=1)
            gx, gy = int(mm_.get("goal_x", 2)), int(mm_.get("goal_y", 2))
            ax.add_patch(plt.Rectangle((gx, gy), 1, 1, color="gold", alpha=0.4, zorder=0))
        if "maze_run" in r:
            m, c, f = r["maze_run"]
            ph = np.char.lower(c["phase"].astype(str))
            for p in PHASE_COL:
                sel = np.nonzero(ph == p)[0]
                for n, j in enumerate(sel):
                    off = {"explore": -0.12, "return": 0.0, "fast": 0.12}[p]
                    xs = [c["x"][j] + 0.5 + off, c["to_x"][j] + 0.5 + off]
                    ys = [c["y"][j] + 0.5 + off, c["to_y"][j] + 0.5 + off]
                    ax.annotate("", xy=(xs[1], ys[1]), xytext=(xs[0], ys[0]),
                                arrowprops=dict(arrowstyle="->", color=PHASE_COL[p], lw=1.8))
                    if n == 0:
                        ax.plot([], [], color=PHASE_COL[p], label=p)
                turns = sel[c["turn_deg"][sel] != 0] if len(sel) else sel
                ax.plot(c["x"][turns] + 0.5, c["y"][turns] + 0.5, "o", ms=5, mfc="none", color=PHASE_COL[p])
        ax.set_xlim(-0.1, W + 0.1); ax.set_ylim(-0.1, H + 0.1); ax.set_aspect("equal")
        ax.set_xticks(np.arange(W) + 0.5, range(W)); ax.set_yticks(np.arange(H) + 0.5, range(H))
        ax.legend(loc="upper left", bbox_to_anchor=(1, 1), fontsize=8)
        ax.set_title(f"{name}: walls found + path (o = turn)")
        save(fig, out, f"{name}_map")
        # ---- 회전 기록 표
        if "maze_run" in r:
            m, c, f = r["maze_run"]
            k = cpm(m); track = float(m.get("track_mm_x10", 1340)) / 10
            t = np.nonzero(c["turn_deg"] != 0)[0]
            if len(t):
                md("", f"**{name} 회전** (이론 90° = {math.pi*track/4*k:.0f} 틱)", "",
                   "| step | 단계 | 칸 | 각도 | 앞 F mm | 회전 전 전진 mm | 왼 틱 | 오른 틱 |", "|---|---|---|---|---|---|---|---|")
                for j in t:
                    md(f"| {int(c['step'][j])} | {c['phase'][j]} | ({int(c['x'][j])},{int(c['y'][j])}) | {int(c['turn_deg'][j])} | "
                       f"{int(c['f_mm'][j])} | {int(c['turn_fwd_mm'][j])} | {int(c['turn_enc_l'][j])} | {int(c['turn_enc_r'][j])} |")
        # ---- 제어 기록
        if "maze_trace" in r:
            mt, ct, _ = r["maze_trace"]
            if len(ct.get("t_ms", [])):
                fig, ax = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
                tt = ct["t_ms"] / 1000
                ax[0].plot(tt, ct["err_l_x10"] / 10, label="L"); ax[0].plot(tt, ct["err_r_x10"] / 10, label="R")
                ax[1].plot(tt, ct["duty_l"], label="L"); ax[1].plot(tt, ct["duty_r"], label="R")
                ax[0].set_ylabel("position error (mm)"); ax[1].set_ylabel("duty"); ax[1].set_xlabel("t (s)")
                for a_ in ax:
                    a_.grid(alpha=0.3); a_.legend(fontsize=8)
                ax[0].set_title(f"{name}: control during the run (every {mt.get('period_ms')} ms)")
                save(fig, out, f"{name}_trace")
            if "x_mm" in ct and len(ct["x_mm"]):
                do_maze_pose(name, r, mt, ct, out)
    md("")


def do_maze_pose(name, r, mt, ct, out):
    """추정 위치: 엔코더 추측항법(바퀴축) → 몸통 가운데, 옆벽 초음파로 좌우 위치 보정. 정답(카메라 등) 없음 = 추정값"""
    cell = float(mt.get("cell_mm", 250)); piv = float(mt.get("pivot_fwd_mm_x10", 360)) / 10
    use = float(mt.get("side_use_mm", 130)); sc = float(mt.get("side_center_mm", 72))
    th = np.radians(ct["heading_x10"] / 10)
    bx = ct["x_mm"] + piv * np.cos(th); by = ct["y_mm"] + piv * np.sin(th)       # 몸통 가운데
    # 단계별 색: maze_run 의 step → phase
    phase_of = {}
    if "maze_run" in r:
        _, cr, _ = r["maze_run"]
        for s_, p_ in zip(cr["step"], np.char.lower(cr["phase"].astype(str))):
            phase_of[int(s_)] = p_
    # 기록에 없는 step (도착 뒤 멈춘 구간 등) 은 바로 앞 step 의 단계로
    ph, last = [], "?"
    for s_ in ct["step"]:
        last = phase_of.get(int(s_), last)
        ph.append(last)
    ph = np.array(ph)
    raw_bx, raw_by, raw_deg = bx.copy(), by.copy(), np.mod(ct["heading_x10"] / 10, 360)

    # ---- 격자 보정: 칸마다 멈췄을 때의 칸/방향은 maze_run 으로 정확히 앎
    #  → 이동 시작 때 몸통 = 그 칸 가운데, 방향 = 그 방위로 맞추고, 엔코더는 이동 한 번 안에서만 적분
    gx, gy, gdeg = bx.copy(), by.copy(), raw_deg.copy()
    if "maze_run" in r:
        _, cr, _ = r["maze_run"]
        HD = {"N": 90.0, "E": 0.0, "S": 270.0, "W": 180.0}
        start = {int(s_): ((x_ + 0.5) * cell, (y_ + 0.5) * cell, HD.get(str(h_), np.nan))
                 for s_, x_, y_, h_ in zip(cr["step"], cr["x"], cr["y"], cr["heading"])}
        steps = ct["step"].astype(int)
        anchor = None
        for i in range(len(steps)):
            if i == 0 or steps[i] != steps[i - 1]:
                if steps[i] in start and not np.isnan(start[steps[i]][2]):
                    a = i - 1 if i > 0 else i        # 바로 앞 표본 = 멈춰서 센서 읽던 때
                    cx0, cy0, h0 = start[steps[i]]
                    anchor = (bx[a], by[a], th[a], cx0, cy0, np.radians(h0))
            if anchor is None:
                continue
            ax0, ay0, t0, cx0, cy0, h0 = anchor
            d = h0 - t0
            dx, dy = bx[i] - ax0, by[i] - ay0
            gx[i] = cx0 + dx * np.cos(d) - dy * np.sin(d)
            gy[i] = cy0 + dx * np.sin(d) + dy * np.cos(d)
            gdeg[i] = np.mod(np.degrees(th[i] + d), 360)
    bx, by = gx, gy
    # 옆벽으로 본 좌우 위치 (곧게 갈 때만): 오른쪽으로 벗어난 양 e
    deg = gdeg
    card = np.round(deg / 90) % 4                    # 0 동, 1 북, 2 서, 3 남
    straight = np.abs(((deg - card * 90 + 180) % 360) - 180) < 8
    L, R = ct["l_mm"], ct["r_mm"]
    hl, hr = (L > 0) & (L < use), (R > 0) & (R < use)
    e = np.full(len(L), np.nan)
    e = np.where(hl & hr, (L - R) / 2, e)
    e = np.where(hl & ~hr, L - sc, e)
    e = np.where(~hl & hr, sc - R, e)
    e = np.where(straight, e, np.nan)
    cx = (np.floor(bx / cell) + 0.5) * cell; cy = (np.floor(by / cell) + 0.5) * cell
    # 오른쪽 방향: 북→+x, 동→-y, 남→-x, 서→+y
    rx = np.select([card == 1, card == 3], [1.0, -1.0], 0.0); ry = np.select([card == 0, card == 2], [-1.0, 1.0], 0.0)
    kx = np.where(np.abs(rx) > 0, cx + rx * e, bx); ky = np.where(np.abs(ry) > 0, cy + ry * e, by)
    ok = ~np.isnan(e)

    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    if "maze_map" in r:
        _, cm, _ = r["maze_map"]
        for j in range(len(cm["x"])):
            x, y = cm["x"][j], cm["y"][j]
            for d, (x0, y0, x1, y1) in {"n": (x, y + 1, x + 1, y + 1), "e": (x + 1, y, x + 1, y + 1),
                                         "s": (x, y, x + 1, y), "w": (x, y, x, y + 1)}.items():
                if cm[f"wall_{d}"][j]:
                    ax.plot([x0 * cell, x1 * cell], [y0 * cell, y1 * cell], "k-", lw=4, solid_capstyle="round")
    W = int(max(4, np.ceil(max(bx.max(), raw_bx.max()) / cell))); H = int(max(4, np.ceil(max(by.max(), raw_by.max()) / cell)))
    for i in range(W):
        for j in range(H):
            ax.plot((i + 0.5) * cell, (j + 0.5) * cell, "+", color="0.6", ms=6)
    ax.plot(raw_bx, raw_by, "--", color="0.55", lw=0.9, label="raw odometry (no correction)")
    for p_, col in list(PHASE_COL.items()) + [("?", "0.5")]:
        m = ph == p_
        if m.any():
            ax.plot(np.where(m, bx, np.nan), np.where(m, by, np.nan), "-", color=col, lw=1.8, label=f"{p_} (grid-corrected)")
    ax.plot(kx[ok], ky[ok], ".", color="m", ms=3, label="side-wall sonar")
    ax.set_aspect("equal"); ax.set_xlim(-10, W * cell + 10); ax.set_ylim(-10, H * cell + 10)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.grid(alpha=0.2)
    ax.legend(loc="upper left", bbox_to_anchor=(1, 1), fontsize=8)
    ax.set_title(f"{name}: estimated body-centre path (+ = cell centre)")
    save(fig, out, f"{name}_path")

    # 표: 좌우 위치 (옆벽 보이는 직진 구간), 끝 위치/방향 오차
    md("", f"**{name} 추정 위치** (엔코더 추측항법 + 옆벽 초음파, 칸마다 격자 보정. 정답 측정 없음 → 추정값)", "")
    if ok.any():
        md(f"- 직진 중 통로 가운데에서 좌우로 벗어난 양 (옆벽 초음파): 평균 {np.nanmean(e):+.1f} mm, "
           f"|평균| {np.nanmean(np.abs(e)):.1f} mm, 최대 {np.nanmax(np.abs(e)):.1f} mm (+ = 오른쪽, {ok.sum()}개 표본)")
    if "maze_run" in r:
        _, cr, _ = r["maze_run"]
        if len(cr.get("to_x", [])):
            fx, fy = (cr["to_x"][-1] + 0.5) * cell, (cr["to_y"][-1] + 0.5) * cell
            hd = {"N": 90, "E": 0, "S": 270, "W": 180}.get(str(cr["to_heading"][-1]), np.nan)
            for lab, X, Y, D in [("엔코더만 (보정 없음)", raw_bx, raw_by, raw_deg), ("격자 보정", bx, by, deg)]:
                dh = ((D[-1] - hd + 180) % 360) - 180
                md(f"- 끝 위치, {lab}: ({X[-1]:.0f}, {Y[-1]:.0f}) mm vs 도착 칸 가운데 ({fx:.0f}, {fy:.0f}) "
                   f"→ 차이 {math.hypot(X[-1] - fx, Y[-1] - fy):.0f} mm, 방향 차이 {dh:+.1f}°")
        # 회전 틱으로 본 실효 바퀴 간격 (회전이 정확히 90°였다고 가정할 때)
        t = np.nonzero(cr["turn_deg"] != 0)[0]
        if len(t):
            mm_run = r["maze_run"][0]
            k = cpm(mm_run); track = float(mm_run.get("track_mm_x10", 1340)) / 10
            per90 = (np.abs(cr["turn_enc_l"][t]) + np.abs(cr["turn_enc_r"][t])) / 2 / (np.abs(cr["turn_deg"][t]) / 90)
            th90 = math.pi * track / 4 * k
            md(f"- 90° 회전 평균 {per90.mean():.0f} 틱 (이론 {th90:.0f}) → 실제로 90°씩 돌았다면 실효 바퀴 간격 "
               f"≈ {track * per90.mean() / th90:.1f} mm (설정 {track:.0f}). CAL TURN 4x90 으로 확인 필요")
    md("")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--out", default="plots")
    ap.add_argument("--duty-min", type=int, default=300)
    a = ap.parse_args()
    files = []
    for p in a.files:
        files += sorted(glob.glob(p)) or [p]
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    groups = {}
    for f in files:
        k = kind_of(f)
        if k is None:
            print(f"? skip {f}")
            continue
        groups.setdefault("track" if k.startswith("track_") else k, []).append(f)

    md("# MiroBot 측정 결과", "")
    order = ["info", "loop", "loop_hist", "ticks_rev", "deadband", "sweep", "step", "track",
             "repeat_cell", "repeat_turn", "sonar"]
    for k in order:
        if k not in groups:
            continue
        fs = groups[k]
        if k == "info": do_info(fs, out)
        elif k == "loop": do_loop(fs, out)
        elif k == "loop_hist": do_loop_hist(fs, out)
        elif k == "deadband":
            for f in fs:
                do_deadband([f], out, a.duty_min)
        elif k == "sweep": do_sweep(fs, out)
        elif k == "step": do_step(fs, out)
        elif k == "track": do_track(fs, out)
        elif k == "repeat_cell": do_repeat_cell(fs, out)
        elif k == "repeat_turn": do_repeat_turn(fs, out)
        elif k == "sonar": do_sonar(fs, out)
        elif k == "ticks_rev": do_ticks_rev(fs, out)
    if any(k in groups for k in ["maze_run", "maze_map", "maze_trace"]):
        do_maze(groups, out)
    (out / "summary.md").write_text("\n".join(summary), encoding="utf-8")
    print(f"\n=> {out / 'summary.md'}")


if __name__ == "__main__":
    main()
