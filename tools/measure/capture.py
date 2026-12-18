"""
capture.py — 로봇이 UART로 보내는 측정 결과("#BEGIN 이름" ~ "#END")를 CSV 파일로 저장

    python capture.py COM5                 # data/ 폴더에 저장
    python capture.py COM5 data/battery_full --tag 8.1V

로봇 메뉴에서 MEASURE → 원하는 측정을 실행하면 블록이 올 때마다
  data/<이름>_<날짜시간>[_<tag>].csv  로 저장된다. 그 밖의 줄은 화면에만 찍는다.
Ctrl+C 로 끝.
"""
import argparse
import datetime
import pathlib
import sys

try:
    import serial  # pyserial
except ImportError:
    sys.exit("pyserial 이 없어요:  pip install -r requirements.txt")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="ST-LINK 가상 COM 포트 (예: COM5)")
    ap.add_argument("out", nargs="?", default="data", help="저장 폴더 (기본 data)")
    ap.add_argument("--tag", default="", help="파일 이름 끝에 붙일 말 (예: 8.1V, 150mm)")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()

    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = None
    lines = 0
    raw_path = out / f"raw_{datetime.datetime.now().strftime('%m%d_%H%M%S')}.txt"
    raw_f = open(raw_path, "w", encoding="utf-8", newline="\n")   # 받은 글자 전부 (블록이 깨져도 남게)
    print(f"listening on {a.port} … (Ctrl+C to stop)  raw -> {raw_path}")
    with serial.Serial(a.port, a.baud, timeout=1) as s:
        while True:
            try:
                raw = s.readline()
            except KeyboardInterrupt:
                break
            if not raw:
                continue
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            raw_f.write(line + "\n"); raw_f.flush()
            if f and (line.startswith("#BEGIN ") or line.startswith("#DUMP END") or line.startswith("== ")):
                f.write("#incomplete=1\n")       # #END 없이 끝난 블록 (주행 중 전원 끔/리셋)
                f.close()
                print(f"<-- saved INCOMPLETE ({lines} data lines)")
                f = None
            if line.startswith("#BEGIN "):
                name = line.split(maxsplit=1)[1].strip()
                stamp = datetime.datetime.now().strftime("%m%d_%H%M%S")
                tag = f"_{a.tag}" if a.tag else ""
                path = out / f"{name}_{stamp}{tag}.csv"
                n = 2
                while path.exists():              # LOG DUMP 은 같은 초에 여러 블록이 나옴 → 덮어쓰지 않게
                    path = out / f"{name}_{stamp}{tag}_{n}.csv"
                    n += 1
                f = open(path, "w", encoding="utf-8", newline="\n")
                lines = 0
                print(f"--> recording {path}")
                continue
            if line == "#END":
                if f:
                    f.close()
                    print(f"<-- saved ({lines} data lines)")
                f = None
                continue
            if f:
                f.write(line + "\n")
                f.flush()
                if not line.startswith("#"):
                    lines += 1
            else:
                print(line)
    if f:
        f.close()
    raw_f.close()


if __name__ == "__main__":
    main()
