"""CSI 호흡 모니터: 수신기 UDP를 받아 1분마다 ①~④ 처리 → 측정 폴더(data/날짜_시각/)에 1분마다 기록 → 브라우저에 표시.
실행: 맥 와이파이를 csi-recv 에 직접 연결한 뒤 python3 server.py → http://127.0.0.1:8000"""

import argparse
import csv
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import socket
import struct
from threading import Event, Lock, Thread
import time
from urllib.parse import parse_qs, urlsplit

import numpy as np
from scipy.signal import butter, find_peaks, sosfiltfilt, welch

WEB = Path(__file__).with_name("web")
DATA = Path(__file__).with_name("data")   # 측정 폴더(날짜_시각/)를 여기 아래에 만듦
RUN_NAME = re.compile(r"\d{8}_\d{6}")      # 측정 폴더 이름 (날짜_시각)

# ===== 설정 =====
UDP_PORT = 5005
HDR = struct.Struct("<IIIbBH")   # CSI 한 건 앞부분: seq, shift, ts, rssi, fwi, len (16B). 뒤에 CSI 256B → 한 건 272B
REC_SIZE = HDR.size + 256
LLTF = np.r_[2:27, 38:64]       # 51개
HTLTF = np.r_[65:93, 100:128]   # 56개
SLOTS = np.r_[LLTF, HTLTF]      # 107개
BLOCK_S, OVERLAP_S = 60, 15     # 원본 진폭: 60초마다 파일에 씀. 호흡: 정지 구간이 2분 넘으면 1분씩 창으로 자름 (이웃 창은 15초 겹침)
SCENE_MIN_S = 5.0               # 이보다 짧은 정지 구간만 비움 (숨 한 번도 안 들어감). 1분보다 짧은 구간도 짧은 채로 살림
LOW_HZ, HIGH_HZ = 0.1, 0.7       # 호흡 대역 (분당 6~42회)
N_TOP = 10
EDGE_S = 5.0                    # 같은 정지 구간의 1분 창이 이어지는 곳: 필터 가장자리 5초씩 버리고 남은 겹침에서 섞음
SCENE_EDGE_S = 1.0              # 정지 구간 양 끝: 필터 가장자리 왜곡이 큰 1초만 버림
MOVE_LP_HZ = 2.0                # 움직임 갈래: 2Hz 위(장비·전파 잡음의 지직거림)만 자름. 아래를 자르면 자세 변경 뒤 높이가 바뀐 채 머무는 '계단'이 사라짐
MOVE_BIN_S = 0.5                # 움직임 갈래 시간 칸: 0.5초 안에서 진폭이 흔들린 크기(표준편차) → 그 칸의 움직임 크기 (갔다 돌아오는 짧은 움직임도 잡힘)
MOVE_K = 4.0                    # 흔들린 크기가 측정 전체 중앙값의 4배를 넘는 칸 = 움직임 (그 칸만 비움)
#   (임시값. 2026-11-29: 10배·앞뒤 2배까지 자르던 것을 4배 하나로 합침. 호흡 상관 차이 0.03 이내. 팔·다리 측정 후 다시 맞출 예정)
MOTION_PLOT_YMAX = 0.03         # motion.png 세로축 고정 (0~0.03, 2026-11-29 측정의 뒤척임 봉우리 0.025가 잘 보이는 눈금. 더 큰 움직임은 위로 잘림)
RATE_S = 30                     # 호흡수 비교 단위: 정지 구간을 30초씩 나눠 정답(방향키)과 CSI 호흡수를 비교 (30초 안 되는 구간은 통째로)

LIVE_S = 3            # 마지막 패킷이 이 안이면 "수신 중"
FIGURES = ("waveform", "motion")   # 화면에 보여 줄 측정 폴더 그림 (waveform.png, motion.png)
LABELS = ("none", "in", "ex")


# ===== 처리: ① 정규화 → [움직임 갈래] → 정지 구간 → [호흡 갈래: 구간 안 1분 창마다 ②③ → ④ 이어 붙이기] =====
def parse(d, k):
    """UDP 묶음 d의 k번째 CSI → (ts, 107개 세기, rssi, 고정 스케일 shift). 길이가 256이 아니면 None"""
    seq, shift, ts, rssi, fwi, ln = HDR.unpack_from(d, k * REC_SIZE)
    if ln != 256:
        return None
    pairs = np.frombuffer(d, np.int8, 256, k * REC_SIZE + HDR.size).astype(float).reshape(128, 2)[SLOTS]
    return ts, np.hypot(pairs[:, 0], pairs[:, 1]), rssi, shift


def normalize(amp):
    """① 패킷 하나의 107개를 그 중앙값으로 나눠 패킷 공통 흔들림(수신기 증폭 변화 등)을 지움. 받을 때 한 번만 하고 두 갈래가 같이 씀"""
    return amp / np.median(amp)


def bin_std(t, x, width):
    """width초 칸마다 표준편차 → (칸 번호들, 패킷마다 몇 번째 칸인지, 칸별 표준편차 (칸 수, 107))"""
    b, idx = np.unique(np.floor(t / width).astype(int), return_inverse=True)
    n = np.bincount(idx)[:, None]
    s1, s2 = np.zeros((len(b), x.shape[1])), np.zeros((len(b), x.shape[1]))
    np.add.at(s1, idx, x)
    np.add.at(s2, idx, x * x)
    mean = s1 / n
    return b, idx, np.sqrt(np.maximum(s2 / n - mean * mean, 0))


def motion_lowpass(t, x):
    """[움직임 갈래] 정규화한 진폭에서 2Hz 위만 자름 (지직거림 제거, 계단·출렁임은 그대로)"""
    fs = (len(t) - 1) / (t[-1] - t[0])
    return sosfiltfilt(butter(4, MOVE_LP_HZ, btype="low", fs=fs, output="sos"), x, axis=0)


def motion_activity(t, x):
    """[움직임 갈래] 2Hz 아래만 남긴 진폭이 0.5초 칸 안에서 흔들린 크기 (서브캐리어별 표준편차의 107개 중앙값)
    → (칸 번호들, 패킷마다 몇 번째 칸인지, 칸마다 흔들린 크기). 아래쪽을 안 잘라서 움직임 시작·끝이 번지지 않음"""
    b, idx, sd = bin_std(t, x, MOVE_BIN_S)
    return b, idx, np.median(sd, axis=1)


def movement(act, med):
    """칸마다 움직임 여부 (med = 측정 전체 흔들린 크기 중앙값): 흔들린 크기가 중앙값의 4배를 넘는 칸"""
    return act > MOVE_K * med


def still_scenes(bt, moving):
    """0.5초 칸 시각·움직임 여부 → 정지 구간 [(시작 초, 끝 초)] (움직임 칸을 뺀 나머지, SCENE_MIN_S 이상만)"""
    still = ~moving
    edges = np.flatnonzero(np.diff(np.r_[0, still.astype(int), 0]))
    scenes = [(bt[a], bt[b - 1] + MOVE_BIN_S) for a, b in zip(edges[::2], edges[1::2])]
    return [(s, e) for s, e in scenes if e - s >= SCENE_MIN_S]


def scene_windows(s, e):
    """정지 구간 안의 창들 [(시작, 끝)]: 창 길이는 1분 이상 2분 미만. 2분이 안 되는 구간은 창 하나,
    넘으면 1분씩 자르고 남는 자투리는 마지막 창에 붙임 (2분 3초 → 1분 + 1분 3초). 이어 붙일 수 있게 앞 창은 15초 더 길게 잡음"""
    n = max(1, int((e - s) // BLOCK_S))
    return [(s + k * BLOCK_S, s + (k + 1) * BLOCK_S + OVERLAP_S if k < n - 1 else e) for k in range(n)]


def breath_window(t, x):
    """[호흡 갈래] 정지 구간 안의 창 하나 (시각, 정규화한 진폭 (패킷 수, 107)) → 파형 1개, 고른 줄기 정보
    ② 0.1~0.7Hz 대역통과 → ③ 호흡 리듬·서브캐리어 간 상관 점수로 상위 10개 골라 부호 맞춰 가중합
    (움직임이 없는 구간이라 높이가 바뀌는 계단도 없음. 평균은 필터가 지움)"""
    n = len(x)
    fs = (n - 1) / (t[-1] - t[0])
    sos = butter(2, [LOW_HZ, HIGH_HZ], btype="bandpass", fs=fs, output="sos")
    f = sosfiltfilt(sos, x, axis=0, padtype="even", padlen=min(n - 1, int(10 * fs)))
    F, P = welch(f, fs=fs, nperseg=min(n, int(30 * fs)), axis=0)
    band = (F >= LOW_HZ) & (F <= HIGH_HZ)
    peak = F[band][np.argmax(P[band], axis=0)]
    total = P[band].sum(axis=0)
    rhythm = np.array([P[band & (np.abs(F - peak[k]) <= 0.05), k].sum() for k in range(f.shape[1])]) / total
    cc = np.corrcoef(f.T)
    np.fill_diagonal(cc, np.nan)
    score = rhythm * np.nanmean(np.abs(cc), axis=1)
    top = np.argsort(-score)[:N_TOP]
    sign = np.sign([np.corrcoef(f[:, top[0]], f[:, k])[0, 1] for k in top])
    weight = score[top] / score[top].sum()
    return (f[:, top] * sign * weight).sum(axis=1), dict(top=top.tolist(), sign=sign.tolist(), score=score[top].tolist())


def join(t0, y0, t, y):
    """④ 같은 정지 구간의 앞 창 파형 (t0, y0) 뒤에 새 창 (t, y)를 이어 붙임: 겹친 부분에서 부호 맞춘 뒤 서서히 섞음"""
    if not len(t0):
        return t, y
    n = int((t <= t0[-1]).sum())
    if n > 1:
        prev = y0[-n:]
        if np.corrcoef(prev, y[:n])[0, 1] < 0:
            y = -y
        w = np.linspace(0, 1, n)
        y0 = np.r_[y0[:-n], (1 - w) * prev + w * y[:n]]
    return np.r_[t0, t[n:]], np.r_[y0, y[n:]]


def ref_wave(t_list, label_list):
    """기준 파형: 키 라벨을 가슴 위치처럼 바꿈 (in 누르는 동안 올라감, ex 동안 내려감) → 같은 호흡 대역 필터, 크기 1"""
    n = len(t_list)
    tt, lab = np.array(t_list[:n]), np.array(label_list[:n])
    v = np.where(lab == "in", 1.0, np.where(lab == "ex", -1.0, 0.0))
    pos = np.concatenate([[0.0], np.cumsum(v[1:] * np.diff(tt))])
    fs = (n - 1) / (tt[-1] - tt[0])
    sos = butter(2, [LOW_HZ, HIGH_HZ], btype="bandpass", fs=fs, output="sos")
    r = sosfiltfilt(sos, pos, padtype="even", padlen=min(n - 1, int(10 * fs)))
    sd = r.std()
    return tt, r / sd if sd > 0 else r


def key_rate(on):
    """정답 호흡수 (회/분): 들숨 키를 누르기 시작한 시각들의 간격 중앙값. 들숨이 3번은 있어야 함 (없으면 nan)"""
    return 60 / np.median(np.diff(on)) if len(on) >= 3 else np.nan


def csi_rate(t, y):
    """CSI 호흡수 (회/분): 파형을 시간을 밀어 가며 자기 자신과 비교(자기상관) → 처음으로 뚜렷하게 다시 겹치는 시간 = 호흡 한 번
    (WiFi-Sleep 과 같은 방식. 잔물결에 걸리지 않게 가장 높은 봉우리의 절반이 넘는 첫 봉우리를 씀)"""
    fs = 50
    g = np.arange(t[0], t[-1], 1 / fs)
    v = np.interp(g, t, y)
    v = v - v.mean()
    n = len(v)
    acf = np.correlate(v, v, "full")[n - 1:] / np.arange(n, 0, -1)
    lo, hi = int(fs / HIGH_HZ), min(int(fs / LOW_HZ), int(n * 0.7))
    peaks = find_peaks(acf[:hi + 1])[0]
    peaks = peaks[(peaks >= lo) & (acf[peaks] > 0)]
    if not len(peaks):
        return np.nan
    return 60 * fs / peaks[np.argmax(acf[peaks] >= 0.5 * acf[peaks].max())]


def save_plot(folder, scenes, tr, r, end):
    """측정 폴더에 waveform.png: 정지 구간별 CSI 파형 (구간 사이는 비움, 연한 빨강) + 키 라벨 기준 파형. 가로축 경과 초"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "AppleGothic"
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(14, 4))
    edges = [0.0, *[v for t, _ in scenes for v in (t[0], t[-1])], end]
    for i, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        if b > a:
            ax.axvspan(a, b, color="#f6d5d5", label=None if i else "비움 (움직임·짧은 구간)")
    if r is not None:
        ax.plot(tr, r, color="#e08a2c", lw=1, label="정답 파형 (방향키, 크기 맞춤)")
    for i, (t, y) in enumerate(scenes):
        ax.plot(t, y, color="#087e69", lw=1.2, label=None if i else "CSI 복원 파형 (정지 구간)")
    ax.set_xlim(0, end)
    ax.set_xlabel("경과 시간 (초)")
    ax.set_ylabel("CSI 상대 진폭")
    ax.set_title(folder.name)
    ax.legend(loc="upper right")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(folder / "waveform.png", dpi=120)
    plt.close(fig)


def save_motion_plot(folder, bt, act, moving):
    """측정 폴더에 motion.png: motion.csv 그대로 — 선 = 0.5초 흔들린 크기(activity), 빨간 띠 = moving 1 (호흡에서 자른 구간). 가로축 경과 초"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "AppleGothic"
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(14, 3.5))
    ax.fill_between(bt, 0, 1, where=moving, step="mid", color="#f3b6b6", transform=ax.get_xaxis_transform(), label="움직임")
    ax.plot(bt, act, color="#7a5195", lw=0.8, label="0.5초 흔들린 크기")
    ax.set_title(f"{folder.name} · 움직임 {np.sum(moving) * MOVE_BIN_S:g}초")
    ax.set_xlabel("경과 시간 (초)")
    ax.set_ylabel("0.5초 흔들린 크기")
    ax.set_xlim(bt[0], bt[-1])
    ax.set_ylim(0, MOTION_PLOT_YMAX)   # 측정끼리 같은 눈금으로 비교
    ax.legend(loc="upper right", ncol=3)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(folder / "motion.png", dpi=120)
    plt.close(fig)


class Measurement:
    """측정 한 번: 패킷을 쌓고 1분마다 원본 진폭만 이어 씀
    → 종료 때 측정 전체로 움직임 → 정지 구간마다 호흡 → 결과 6개 저장 (amplitude.csv, waveform.csv, motion.csv, rate.csv, waveform.png, motion.png)"""

    def __init__(self):
        self.folder = DATA / f"{datetime.now():%Y%m%d_%H%M%S}"
        self.folder.mkdir(parents=True)
        self.t_list, self.label_list, self.shift_list, self.norm_list = [], [], [], []   # norm_list: ① 정규화한 진폭 (두 갈래가 씀)
        self.raw_buf = []   # 원본 진폭: amplitude.csv 에 쓸 때까지만 (최대 1분) 들고 있다가 비움
        self.prev, self.t = None, 0.0
        self.wall0 = None   # 첫 패킷을 받은 현재 시각 (epoch 초). 시각 = wall0 + 경과 초
        self.blocks = []   # amplitude.csv 에 쓴 1분 묶음의 끝 시각 (화면 표시용)
        self.scenes = []   # 호흡: 정지 구간마다 (시각, 파형). 종료 때만 만듦
        self.amp_n = 0
        self.stop = Event()
        self.thread = Thread(target=self.blocker, daemon=True)
        self.thread.start()

    def push(self, ts, amp, label, shift):
        """수신 스레드에서 패킷마다 호출"""
        if self.prev is None:
            self.wall0 = time.time()
        else:
            self.t += ((ts - self.prev) % 2**32) / 1e6   # ESP32 시계 한 바퀴 넘어가도 이어짐
        self.prev = ts
        self.t_list.append(self.t)
        self.label_list.append(label)
        self.shift_list.append(shift)
        self.raw_buf.append(amp)
        self.norm_list.append(normalize(amp))   # 마지막에 추가: len(norm_list) 까지는 시각·라벨·shift·원본·정규화가 다 채워져 있음

    def breathe(self, scenes):
        """[호흡 갈래] 정지 구간마다: 1분 창들로 나눠 창마다 필터·줄기 고르기 → 같은 구간의 창끼리 이어 붙임
        창이 이어지는 곳은 필터 가장자리 5초씩, 구간 양 끝은 1초만 버림. 구간끼리 위아래 방향은 제각각"""
        t_all = np.array(self.t_list[:len(self.norm_list)])
        self.scenes = []
        for s, e in scenes:
            ts, ys = np.empty(0), np.empty(0)
            wins = scene_windows(s, e)
            for k, (a, b) in enumerate(wins):
                i0, i1 = np.searchsorted(t_all, [a, b])
                t = t_all[i0:i1]
                y, _ = breath_window(t, np.array(self.norm_list[i0:i1]))
                keep = (t >= a + (EDGE_S if k else SCENE_EDGE_S)) & (t <= b - (EDGE_S if k < len(wins) - 1 else SCENE_EDGE_S))
                ts, ys = join(ts, ys, t[keep], y[keep])
            self.scenes.append((ts, ys))

    def clock(self, t):
        """경과 초 → 현재 시각 문자열 (예: 2026-11-27T14:03:21.123)"""
        return datetime.fromtimestamp(self.wall0 + t).isoformat(timespec="milliseconds")

    def write_amplitude(self):
        """측정 폴더 amplitude.csv 에 새로 쌓인 원본 진폭 줄을 이어 쓰고, 쓴 만큼 raw_buf 에서 지움"""
        k = len(self.raw_buf)   # 지금까지 쌓인 것만 (쓰는 동안 수신 스레드가 뒤에 더 붙여도 됨)
        with open(self.folder / "amplitude.csv", "a", newline="") as f:
            w = csv.writer(f)
            if self.amp_n == 0:
                w.writerow(["time", "label", "shift", *[f"c{i}" for i in range(len(SLOTS))]])
            for j in range(k):
                i = self.amp_n + j
                w.writerow([self.clock(self.t_list[i]), self.label_list[i], self.shift_list[i], *[f"{v:.6g}" for v in self.raw_buf[j]]])
        del self.raw_buf[:k]
        self.amp_n += k

    def write_waveform(self, end):
        """측정 폴더 waveform.csv + waveform.png: 정지 구간의 파형 + 그 시각의 키 라벨 (정답) + 구간 번호. 움직임 구간은 줄이 없음"""
        t_all = np.array(self.t_list)
        with open(self.folder / "waveform.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time", "breath", "label", "scene"])
            for i, (ts, ys) in enumerate(self.scenes, 1):
                label = np.array(self.label_list)[np.searchsorted(t_all, ts).clip(max=len(t_all) - 1)]
                for t, y, lab in zip(ts, ys, label):
                    w.writerow([self.clock(t), f"{y:.6g}", lab, i])
        tr, r = ref_wave(self.t_list, self.label_list)
        m = tr <= end
        y_sd = np.concatenate([y for _, y in self.scenes]).std()
        if r.std() > 0:   # 그림에서만: 정지 구간마다 키 라벨 기준 파형과 위아래 방향을 맞춤 (csv 는 나온 그대로. 방향 판단은 아직 안 함)
            shown = [(t, y * (-1 if np.corrcoef(y, np.interp(t, tr, r))[0, 1] < 0 else 1)) for t, y in self.scenes]
            save_plot(self.folder, shown, tr[m], r[m] * y_sd, end)   # 기준 파형만 CSI 파형 크기에 맞춤
        else:   # 라벨을 안 누른 측정
            save_plot(self.folder, self.scenes, tr[m], None, end)

    def write_rate(self):
        """측정 폴더 rate.csv: 정지 구간을 30초씩 나눠 정답(방향키) 호흡수 · CSI 호흡수 · 오차 (회/분). 구할 수 없는 칸은 비움"""
        lab = np.array(self.label_list)
        on = np.array(self.t_list)[np.flatnonzero((lab[1:] == "in") & (lab[:-1] != "in")) + 1]   # 들숨 키를 누르기 시작한 시각
        with open(self.folder / "rate.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["start", "end", "key_bpm", "csi_bpm", "error"])
            for ts, ys in self.scenes:
                edges = np.linspace(ts[0], ts[-1], max(1, int((ts[-1] - ts[0]) // RATE_S)) + 1)
                for a, b in zip(edges, edges[1:]):
                    m = (ts >= a) & (ts <= b)
                    key, csi = key_rate(on[(on >= a) & (on <= b)]), csi_rate(ts[m], ys[m])
                    w.writerow([self.clock(a), self.clock(b), *["" if np.isnan(v) else f"{v:.2f}" for v in (key, csi, abs(key - csi))]])

    def write_motion(self, bt, act, moving):
        """측정 폴더 motion.csv + motion.png: 0.5초마다 흔들린 크기, 움직임 여부 0/1 (호흡에서 자른 구간)"""
        with open(self.folder / "motion.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time", "activity", "moving"])
            for sec, a, m in zip(bt, act, moving):
                w.writerow([self.clock(sec), f"{a:.6g}", int(m)])
        save_motion_plot(self.folder, bt, act, moving)

    def blocker(self):
        end = BLOCK_S
        while not self.stop.is_set():
            n = len(self.norm_list)
            if n and self.t_list[n - 1] >= end:
                self.write_amplitude()
                self.blocks.append(end)
                end += BLOCK_S
            time.sleep(1)

    def finish(self):
        """종료: 측정 전체로 움직임 (전체 중앙값 기준) → 움직임을 자른 정지 구간마다 호흡 → 파일·그래프 저장"""
        self.stop.set()
        self.thread.join()
        if not self.blocks:   # 1분이 안 된 측정은 결과 없음
            return
        self.write_amplitude()   # 마지막 1분이 안 찬 진폭까지
        n = len(self.norm_list)
        t = np.array(self.t_list[:n])
        b, _, act = motion_activity(t, motion_lowpass(t, np.array(self.norm_list)))   # [움직임 갈래] ① 정규화 → 2Hz 위만 자름 → 0.5초 칸마다 흔들린 크기
        bt = b * MOVE_BIN_S
        moving = movement(act, np.median(act))
        self.write_motion(bt, act, moving)
        self.breathe(still_scenes(bt, moving))
        if self.scenes:   # 5초 넘는 정지 구간이 하나도 없으면 waveform 파일 없음
            self.write_waveform(bt[-1] + MOVE_BIN_S)
            self.write_rate()


def rate_summary(folder):
    """rate.csv → 화면에 보여 줄 평균 {정답, CSI, 오차} (회/분). 정답이 있으면 둘 다 구한 구간끼리만 평균. 파일이 없으면 None"""
    path = folder / "rate.csv"
    if not path.exists():
        return None
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    both = [r for r in rows if r["error"]]
    mean = lambda rs, k: round(float(np.mean([float(r[k]) for r in rs])), 2) if rs else None
    return {"key": mean(both, "key_bpm"), "csi": mean(both or [r for r in rows if r["csi_bpm"]], "csi_bpm"),
            "error": mean(both, "error"), "compared": len(both), "total": len(rows)}


class Monitor:
    """수신은 서버가 켜져 있는 동안 계속 (RSSI·연결 상태 표시), 기록은 측정 시작~종료 사이에만"""

    def __init__(self):
        self.lock = Lock()
        self.run = None        # 진행 중인 측정
        self.last = None       # 마지막으로 끝난 측정 (화면에 남겨 둠)
        self.label = "none"
        self.last_packet, self.rssi, self.error = None, None, ""
        self.shift = None          # 수신기 고정 스케일 shift (1 클수록 값이 2배)
        self.shift_change = None   # 마지막 재조정: {"time": 현재 시각 epoch 초, "from", "to"}
        Thread(target=self.receive, daemon=True).start()

    def receive(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("", UDP_PORT))
        except OSError:
            self.error = f"UDP {UDP_PORT} 포트를 열 수 없습니다. 같은 포트를 쓰는 다른 프로그램을 끄고 서버를 다시 켜세요."
            return
        while True:
            d, _ = sock.recvfrom(4096)
            for k in range(len(d) // REC_SIZE):
                p = parse(d, k)
                if p is None:
                    continue
                ts, amp, self.rssi, shift = p
                if self.shift is not None and shift != self.shift:   # 수신기가 잘림·너무 작음 때문에 재조정함
                    self.shift_change = {"time": time.time(), "from": self.shift, "to": shift}
                self.shift = shift
                self.last_packet = time.monotonic()
                run = self.run
                if run is not None:
                    run.push(ts, amp, self.label, shift)

    def start(self):
        with self.lock:
            if self.run is None:
                self.run = Measurement()

    def finish(self):
        with self.lock:
            run, self.run = self.run, None
        if run is not None:
            run.finish()
            self.last = run

    def records(self):
        """측정 폴더 목록, 최신 먼저. 그림마다 수정 시각 (없으면 None) → 화면이 바뀐 그림만 다시 받음. rate: 호흡수 비교 요약"""
        folders = sorted((p for p in DATA.glob("*") if p.is_dir() and RUN_NAME.fullmatch(p.name)), reverse=True) if DATA.exists() else []
        mtime = lambda p: int(p.stat().st_mtime) if p.exists() else None
        return [{"name": p.name, **{f: mtime(p / f"{f}.png") for f in FIGURES}, "rate": rate_summary(p)} for p in folders]

    def state(self):
        live = self.last_packet is not None and time.monotonic() - self.last_packet < LIVE_S
        run = self.run or self.last
        out = {"connection": "live" if live else "waiting", "rssi": self.rssi if live else None, "error": self.error,
               "shift": self.shift if live else None, "shift_change": self.shift_change,
               "label": self.label, "recording": self.run is not None, "block_s": BLOCK_S, "run": None}
        if run is not None:
            out["run"] = {
                "name": run.folder.name,
                "seconds": round(run.t, 2),
                "samples": len(run.norm_list),
                "blocks": len(run.blocks),
            }
        return out


class Handler(BaseHTTPRequestHandler):
    ASSETS = {"/": ("index.html", "text/html"), "/app.css": ("app.css", "text/css"), "/app.js": ("app.js", "text/javascript")}

    def log_message(self, format, *args):
        if not self.path.startswith("/api/"):
            super().log_message(format, *args)

    def send(self, data, kind, status=HTTPStatus.OK):
        self.send_response(status)
        self.send_header("Content-Type", f"{kind}; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def json(self, value, status=HTTPStatus.OK):
        self.send(json.dumps(value, ensure_ascii=False).encode("utf-8"), "application/json", status)

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path == "/api/state":
            return self.json(self.server.monitor.state())
        if url.path == "/api/records":
            return self.json(self.server.monitor.records())
        if url.path == "/api/figure":   # 측정 폴더의 waveform.png / motion.png
            q = parse_qs(url.query)
            name, fig = q.get("name", [""])[0], q.get("fig", [""])[0]
            path = DATA / name / f"{fig}.png"
            if not RUN_NAME.fullmatch(name) or fig not in FIGURES or not path.is_file():
                return self.send_error(HTTPStatus.NOT_FOUND)
            return self.send(path.read_bytes(), "image/png")
        if url.path in self.ASSETS:
            name, kind = self.ASSETS[url.path]
            return self.send((WEB / name).read_bytes(), kind)
        self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin and origin != f"http://{self.headers.get('Host')}":   # 다른 사이트에서 보낸 요청은 막음
            return self.json({"error": "허용되지 않은 요청"}, HTTPStatus.FORBIDDEN)
        monitor = self.server.monitor
        if self.path == "/api/start":
            monitor.start()
        elif self.path == "/api/stop":
            monitor.finish()
        elif self.path == "/api/label":
            data = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if data.get("label") in LABELS:
                monitor.label = data["label"]
        else:
            return self.json({"error": "없는 요청"}, HTTPStatus.NOT_FOUND)
        self.json({"ok": True})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.monitor = Monitor()
        print(f"CSI monitor: http://127.0.0.1:{server.server_port}  (측정 폴더: {DATA})", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            server.monitor.finish()   # 측정 중이었다면 멈춤 (1분마다 쓴 것까지만 남음)
            print("\nCSI monitor stopped.")


if __name__ == "__main__":
    main()
