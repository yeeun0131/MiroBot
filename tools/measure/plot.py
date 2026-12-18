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
         "repeat_cell", "repeat_turn", "sonar", "ticks_rev"]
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
    (out / "summary.md").write_text("\n".join(summary), encoding="utf-8")
    print(f"\n=> {out / 'summary.md'}")


if __name__ == "__main__":
    main()
