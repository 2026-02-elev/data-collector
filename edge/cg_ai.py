"""CellGuard 엣지 AI: MLOps 모델 추론, 게이트웨이 OTA 갱신, 이상 판정.

numpy와 표준 라이브러리만 쓴다 (Pi Zero 2 W에 추가 설치 없이).

추론 코드는 MLOps `app/edge_ref` (residual.py, classifier.py, load_check.py)를 그대로 옮긴 것이다.
OTA 패키지의 test_vectors.json으로 이 코드가 서버와 같은 값을 내는지 설치 전에 확인한다 (학습-서빙 불일치 방지).

모델 (MLOps 이름 → 엣지가 하는 일)
    residual    ② 잔차 + EWMA. 1초 측정마다 셀별 점수. 실측 모델은 온도 상승 점수라 과열을 맡는다
    classifier  ③ 고장 분류기. 최근 20초 창으로 셀별 정상/내부저항/누설/과열. 실측에서 누설·과열을 맡는다
                멀티레이블 모델(classifier_type=multilabel)이면 셀마다 고장을 여러 개 낸다 (한 셀의 누설+과열 등)
    load_esr    부하 측정(CGP) 내부저항 판정. 부하 전압과 직전 휴지 전압 차이로 내부저항 증가 셀을 찾는다

게이트웨이 이름 (OTA·ai_prediction_v1·telemetry model_ver에 쓰는 이름, 계약 A)
    residual → residual,  classifier → fault_classifier,  load_esr → load_classifier
    게이트웨이 버전은 "{게이트웨이 이름}-{MLOps 버전}" (예: fault_classifier-v3). 버전은 게이트웨이 전체에서 유일하다

ADR-006: 이 판정은 진단 정보다. 펌웨어 보호(①)를 대신하거나 우회하지 않는다. Pi는 판정 결과로 출력을 켜지 않는다.
"""
from __future__ import annotations

import hashlib
import io
import json
import queue
import shutil
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

# =========================================================================== ② residual (edge_ref/residual.py)
REGIMES = ["rest", "charge", "discharge", "transition"]
Z_CLIP = 50.0


def temp_deviation(temp: np.ndarray) -> np.ndarray:
    temp = np.asarray(temp, dtype=float)
    ok = np.isfinite(temp)
    out = np.full(len(temp), np.nan)
    if ok.sum() < 3:
        return out
    for k in np.flatnonzero(ok):
        out[k] = temp[k] - temp[ok & (np.arange(len(temp)) != k)].mean()
    return out


def features(dv, v_prev, i, di, use_current):
    n = len(dv)
    others = (dv.sum() - dv) / (n - 1)
    cols = [others, v_prev, np.ones(n)]
    if use_current:
        cols += [np.full(n, i), np.full(n, di)]
    return np.stack(cols, axis=-1)


def regime_index(charge: bool, discharge: bool) -> int:
    return 1 if charge else 2 if discharge else 0


class ResidualScorer:
    def __init__(self, model: dict, calibration: dict | None = None):
        self.coef = np.asarray(model["coef"], dtype=float)
        self.pack_normalized = bool(model.get("pack_normalized", False))
        self.gain = None
        if self.pack_normalized:
            g = (calibration or {}).get("cell_gain")
            self.gain = np.asarray(g if g is not None else [1.0] * self.coef.shape[1], dtype=float)
        self.std = np.asarray(model["residual_std_mv"], dtype=float) / 1000.0
        self.use_current = bool(model.get("use_current", False))
        self.temp_std = None if model.get("temp_std_c") is None else np.asarray(model["temp_std_c"], dtype=float)
        self.temp_offset = np.asarray(model.get("temp_offset_c") or [0.0] * self.coef.shape[1], dtype=float)
        self.temp_mode = model.get("temp_mode", "level")
        self.temp_lam_base = float(model.get("temp_base_lambda", 1 / 300))
        self.temp_lam_fast = float(model.get("temp_fast_lambda", 0.2))
        self.temp_base = np.full(self.coef.shape[1], np.nan)
        self.lam = float(model["ewma_lambda"])
        self.lam_slow = None if model.get("ewma_lambda_slow") is None else float(model["ewma_lambda_slow"])
        self.threshold = float(model["threshold"])
        self.max_gap = float(model.get("max_gap_s", 2.5))
        self.norm = np.sqrt(self.lam / (2 - self.lam))
        self.norm_slow = None if self.lam_slow is None else np.sqrt(self.lam_slow / (2 - self.lam_slow))
        n = self.coef.shape[1]
        self.ewma_v = np.zeros(n)
        self.ewma_slow = np.zeros(n)
        self.ewma_t = np.zeros(n)
        self._prev = None

    def _out(self, n, valid, dv_hat=None, z=None, reg=-1):
        sv = np.abs(self.ewma_v) / self.norm
        if self.lam_slow is not None:
            sv = np.maximum(sv, np.abs(self.ewma_slow) / self.norm_slow)
        st = self.ewma_t.copy() if self.temp_mode == "rise" else np.abs(self.ewma_t) / self.norm
        score = np.maximum(sv, st)
        return {"valid": valid, "regime": reg,
                "dv_hat": np.zeros(n) if dv_hat is None else dv_hat,
                "z": np.zeros(n) if z is None else z,
                "score_v": sv, "score_t": st, "score": score, "alarm": score > self.threshold}

    def _temp_update(self, temp):
        if self.temp_std is None:
            return
        ok = ~np.isnan(temp)
        if ok.sum() < 3:
            return
        if self.temp_mode == "rise":
            dev = temp_deviation(temp)
            okd = np.isfinite(dev)
            self.temp_base = np.where(okd & np.isnan(self.temp_base), dev, self.temp_base)
            zt = np.where(okd, np.clip((dev - self.temp_base) / self.temp_std, 0.0, Z_CLIP), 0.0)
            self.temp_base = np.where(okd, (1 - self.temp_lam_base) * self.temp_base + self.temp_lam_base * dev,
                                      self.temp_base)
            self.ewma_t = np.where(okd, (1 - self.temp_lam_fast) * self.ewma_t + self.temp_lam_fast * zt, self.ewma_t)
            return
        zt = np.zeros(len(temp))
        for k in np.flatnonzero(ok):
            others = temp[ok & (np.arange(len(temp)) != k)]
            zt[k] = (temp[k] - others.mean() - self.temp_offset[k]) / self.temp_std[k]
        zt = np.clip(zt, -Z_CLIP, Z_CLIP)
        self.ewma_t = np.where(ok, (1 - self.lam) * self.ewma_t + self.lam * zt, self.ewma_t)

    def update(self, step: dict) -> dict:
        v = np.asarray(step["v"], dtype=float)
        n = len(v)
        temp = np.asarray(step.get("temp", [np.nan] * n), dtype=float)
        i = float(step.get("i", np.nan))
        reg_now = regime_index(step["charge"], step["discharge"])
        self._temp_update(temp)
        bad = np.isnan(v).any() or (self.use_current and np.isnan(i))
        if bad:
            self._prev = None
            return self._out(n, False)
        prev = self._prev
        self._prev = (float(step["t"]), v, i, reg_now)
        if prev is None or step["t"] - prev[0] > self.max_gap:
            return self._out(n, False)
        t_prev, v_prev, i_prev, reg_prev = prev
        r = 3 if reg_now != reg_prev else reg_now
        dv = v - v_prev
        if self.gain is not None:
            dv = dv / self.gain
        x = features(dv, v_prev, i, i - i_prev if self.use_current else 0.0, self.use_current)
        dv_hat = (x * self.coef[r]).sum(axis=-1)
        z = np.clip((dv - dv_hat) / self.std[r], -Z_CLIP, Z_CLIP)
        self.ewma_v = (1 - self.lam) * self.ewma_v + self.lam * z
        if self.lam_slow is not None:
            self.ewma_slow = (1 - self.lam_slow) * self.ewma_slow + self.lam_slow * z
        return self._out(n, True, dv_hat, z, r)


# =========================================================================== ③ classifier (edge_ref/classifier.py)
FEATURES = ["z_mean", "z_std", "z_min", "z_max", "rest_slope_mv_s", "has_rest", "load_offset_mv", "has_load",
            "max_jump_mv", "temp_dev_c", "temp_valid", "temp_rise_c", "frac_charge", "frac_discharge", "v_mean",
            "abs_current_a", "current_valid"]


def _relative(x: np.ndarray) -> np.ndarray:
    out = np.full_like(x, np.nan)
    for k in range(x.shape[1]):
        others = np.delete(x, k, axis=1)
        with np.errstate(all="ignore"):
            m = np.nanmean(others, axis=1) if np.isfinite(others).any() else np.full(len(x), np.nan)
        out[:, k] = x[:, k] - m
    return out


def _slope(t, y):
    ok = np.isfinite(y)
    if ok.sum() < 10:
        return None
    tt, yy = t[ok] - t[ok].mean(), y[ok]
    den = (tt ** 2).sum()
    return None if den == 0 else float((tt * (yy - yy.mean())).sum() / den)


def window_features(t, v, z, reg, temp, i) -> np.ndarray:
    n = v.shape[1]
    d = _relative(v) * 1000.0
    tdev = _relative(temp)
    rest = reg == 0
    load = reg != 0
    feats = np.zeros((n, len(FEATURES)))
    cur_ok = np.isfinite(i)
    for k in range(n):
        zk = z[:, k]
        dk = d[:, k]
        f = feats[k]
        f[0:4] = [zk.mean(), zk.std(), zk.min(), zk.max()]
        s = _slope(t[rest], dk[rest]) if rest.sum() >= 10 else None
        f[4], f[5] = (s, 1.0) if s is not None else (0.0, 0.0)
        a, b = dk[load & np.isfinite(dk)], dk[rest & np.isfinite(dk)]
        f[6], f[7] = (a.mean() - b.mean(), 1.0) if len(a) >= 3 and len(b) >= 3 else (0.0, 0.0)
        jumps = np.abs(np.diff(dk))
        f[8] = float(np.nanmax(jumps)) if np.isfinite(jumps).any() else 0.0
        tk = tdev[:, k]
        ok = np.isfinite(tk)
        f[9] = float(tk[ok].mean()) if ok.any() else 0.0
        f[10] = float(ok.mean())
        f[11] = float(tk[ok][-1] - tk[ok][0]) if ok.sum() >= 2 else 0.0
        f[12], f[13] = float((reg == 1).mean()), float((reg == 2).mean())
        vk = v[:, k][np.isfinite(v[:, k])]
        f[14] = float(vk.mean()) if len(vk) else 0.0
        f[15] = float(np.abs(i[cur_ok]).mean()) if cur_ok.any() else 0.0
        f[16] = float(cur_ok.mean())
    return feats


FAULT_CLASSES = ("esr", "leak", "heat")      # 멀티레이블 출력 순서이자, 확률이 같을 때 대표 label 우선순위


def _sigmoid(z: np.ndarray) -> np.ndarray:
    """큰 로짓에서도 넘치지 않는 sigmoid (MLOps edge_ref/classifier.py와 같은 계산)."""
    z = np.asarray(z, dtype=float)
    out = np.empty(z.shape, dtype=float)
    with np.errstate(over="ignore", under="ignore"):
        pos = z >= 0
        out[pos] = 1.0 / (1.0 + np.exp(-z[pos]))
        ez = np.exp(z[~pos])
        out[~pos] = ez / (1.0 + ez)
    return out


def mlp_forward(model: dict, x: np.ndarray) -> np.ndarray:
    """단일 레이블(기존)은 softmax (N, 클래스). classifier_type=multilabel이면 고장별 독립 sigmoid (N, 고장)."""
    h = (x - np.asarray(model["norm_mean"])) / np.asarray(model["norm_std"])
    layers = model["layers"]
    for k, layer in enumerate(layers):
        h = h @ np.asarray(layer["W"]) + np.asarray(layer["b"])
        if k < len(layers) - 1:
            h = np.maximum(h, 0.0)
    if model.get("classifier_type") == "multilabel":
        return _sigmoid(h)
    h = h - h.max(axis=1, keepdims=True)
    e = np.exp(h)
    return e / e.sum(axis=1, keepdims=True)


class FaultClassifier:
    """셀마다 고장 판정. 모델 파일의 classifier_type으로 두 방식이 갈린다.
        없음 / single_label / softmax   기존. 셀마다 클래스 하나 (label)
        multilabel                      ESR·LEAK·HEAT 독립 확률, 모델 파일의 thresholds 이상이면 그 고장 (labels, 여러 개 가능)
    출력: probs, label(셀마다 대표 하나), labels(셀마다 고장 목록, 정상이면 []), classifier_type, classes."""

    def __init__(self, model: dict):
        kind = model.get("classifier_type")
        if kind not in (None, "single_label", "softmax", "multilabel"):
            raise ValueError(f"unknown classifier_type {kind!r}")
        self.multi = kind == "multilabel"
        self.model = model
        self.window = int(model["window_s"])
        self.min_valid = float(model.get("min_valid_frac", 0.5))
        self.use_current = bool(model.get("use_current", False))
        if self.multi:
            if model.get("output_activation") != "sigmoid":
                raise ValueError("multilabel model needs output_activation 'sigmoid'")
            self.classes = [str(c).lower() for c in model["classes"]]
            if any(c not in FAULT_CLASSES for c in self.classes):
                raise ValueError(f"multilabel classes must be in {FAULT_CLASSES}: {self.classes}")
            thr = {str(k).lower(): float(v) for k, v in (model.get("thresholds") or {}).items()}
            if set(thr) != set(self.classes) or not all(0.0 < v <= 1.0 for v in thr.values()):
                raise ValueError("multilabel model needs thresholds in (0, 1] for every class")
            self.thresholds = np.array([thr[c] for c in self.classes])
        else:
            self.classes = model["classes"]
        self.residual = ResidualScorer(model["residual"])
        self.buf = deque(maxlen=self.window)

    def update(self, step: dict) -> dict | None:
        r = self.residual.update(step)
        reg = 1 if step["charge"] else 2 if step["discharge"] else 0
        i = float(step.get("i", np.nan)) if self.use_current else np.nan
        self.buf.append((float(step["t"]), np.asarray(step["v"], float), r["z"] if r["valid"] else np.full(4, np.nan),
                         reg, np.asarray(step.get("temp", [np.nan] * 4), float), i))
        if len(self.buf) < self.window:
            return None
        t, v, z, reg_a, temp, i = (np.array([b[j] for b in self.buf]) for j in range(6))
        valid = np.isfinite(z).all(axis=1)
        if valid.mean() < self.min_valid:
            return None
        zz = np.where(np.isfinite(z), z, 0.0)
        probs = mlp_forward(self.model, window_features(t, v, zz, reg_a, temp, i))
        if not self.multi:
            label = [self.classes[j] for j in probs.argmax(axis=1)]
            return {"probs": probs, "label": label, "labels": [[] if c == "normal" else [c] for c in label],
                    "classifier_type": "single_label", "classes": list(self.classes)}
        labels = [[c for c, on in zip(self.classes, row) if on] for row in probs >= self.thresholds]
        label = [max(ls, key=lambda c, k=k: (probs[k, self.classes.index(c)], -FAULT_CLASSES.index(c)))
                 if ls else "normal" for k, ls in enumerate(labels)]
        return {"probs": probs, "label": label, "labels": labels, "classifier_type": "multilabel",
                "classes": list(self.classes)}


# =========================================================================== load ESR (edge_ref/load_check.py)
def relative_drop_mv(v_rest, v_load) -> np.ndarray:
    drop = (np.asarray(v_rest, float) - np.asarray(v_load, float)) * 1000.0
    n = len(drop)
    return np.array([drop[k] - np.delete(drop, k).mean() for k in range(n)])


class LoadEsrCheck:
    def __init__(self, model: dict):
        self.mean = np.asarray(model["rel_drop_mean_mv"], float)
        self.std = np.asarray(model["rel_drop_std_mv"], float)
        self.threshold = float(model["threshold"])

    def check(self, v_rest, v_load) -> dict:
        vr, vl = np.asarray(v_rest, float), np.asarray(v_load, float)
        if not (np.isfinite(vr).all() and np.isfinite(vl).all()):
            return {"z": np.full(4, np.nan), "alarm": np.zeros(4, bool), "cell": None, "valid": False}
        z = (relative_drop_mv(vr, vl) - self.mean) / self.std
        alarm = z > self.threshold
        return {"z": z, "alarm": alarm, "cell": int(np.argmax(z)) + 1 if alarm.any() else None, "valid": True}


RUNNERS = {"residual": ResidualScorer, "classifier": FaultClassifier, "load_esr": LoadEsrCheck}
MODEL_NAMES = tuple(RUNNERS)
GATEWAY_NAMES = {"residual": "residual", "classifier": "fault_classifier", "load_esr": "load_classifier"}
DEPLOY_STATUS = {"applied": "success", "failed": "failed", "rolled_back": "rolled_back"}


def gateway_version(name: str, version) -> str | None:
    """MLOps 버전(v3) → 게이트웨이 버전(fault_classifier-v3). 이미 접두어가 있으면 그대로."""
    if version is None:
        return None
    g, v = GATEWAY_NAMES[name], str(version)
    return v if v.startswith(g + "-") else f"{g}-{v}"


# =========================================================================== OTA (edge_ref/ota_agent.py)
def as_step(inp: dict) -> dict:
    def arr(x):
        return np.array([np.nan if v is None else float(v) for v in x], dtype=float)
    return {"t": float(inp["t"]), "v": arr(inp["v"]), "i": np.nan if inp.get("i") is None else float(inp["i"]),
            "temp": arr(inp.get("temp") or [None] * len(inp["v"])),
            "charge": bool(inp["charge"]), "discharge": bool(inp["discharge"])}


def _origin(url: str) -> str:
    p = urllib.parse.urlsplit(url)
    return f"{p.scheme}://{p.netloc}".lower()


class Http:
    """API 게이트웨이 (gateway_url, 예: https://cellguard.misakachan.moe/api/v1).

    인증은 Authorization: Bearer <EDGE_TOKEN>. 토큰은 gateway_url과 같은 출처(scheme+host)에만 붙인다
    (download_url이 다른 호스트를 가리켜도 토큰이 새지 않게)."""

    def __init__(self, base_url: str, token: str | None, timeout: float = 20):
        self.base, self.token, self.timeout = base_url.rstrip("/"), token, timeout
        self.origin = _origin(self.base)

    def _headers(self, url: str, extra=None) -> dict:
        h = {"User-Agent": "cellguard-edge"}
        if self.token and _origin(url) == self.origin:
            h["Authorization"] = f"Bearer {self.token}"
        h.update(extra or {})
        return h

    def resolve(self, url: str) -> str:
        """download_url 같은 호스트 기준 경로(/api/v1/...)나 절대 URL → 절대 URL."""
        return urllib.parse.urljoin(self.base + "/", url)

    def get(self, path: str):
        """gateway_url 아래 경로 (/ota/targets/...)."""
        return self._get(self.base + path)

    def get_url(self, url: str):
        """서버가 준 URL (호스트 기준 경로 또는 절대 URL)."""
        return self._get(self.resolve(url))

    def _get(self, url: str):
        req = urllib.request.Request(url, headers=self._headers(url))
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return r.status, dict(r.headers), r.read()
        except urllib.error.HTTPError as e:
            return e.code, dict(e.headers), e.read()

    def post_json(self, path: str, body: dict) -> int:
        url = self.base + path
        req = urllib.request.Request(url, data=json.dumps(body).encode("utf-8"), method="POST",
                                     headers=self._headers(url, {"Content-Type": "application/json"}))
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code


def _header(headers: dict, key: str):
    return next((v for k, v in headers.items() if k.lower() == key.lower()), None)


class ModelSlot:
    """모델 하나의 설치 폴더: <root>/<name>/{current,previous,incoming,broken}."""

    def __init__(self, root: Path, name: str):
        self.name = name
        self.root = Path(root) / name
        self.factory = RUNNERS[name]

    @property
    def current_version(self):
        p = self.root / "current" / "manifest.json"
        try:
            return json.loads(p.read_text(encoding="utf-8"))["version"]
        except (OSError, ValueError, KeyError):
            return None

    def model(self) -> dict | None:
        p = self.root / "current" / "model.json"
        try:
            return json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None

    def runner(self, calibration: dict | None = None):
        m = self.model()
        if m is None:
            return None
        if self.name == "residual" and m.get("pack_normalized"):
            return self.factory(m, calibration)
        return self.factory(m)

    def verify(self, data: bytes, expected_sha: str | None):
        """(ok, 설명, 파일들, manifest). 체크섬 2단계 + 테스트 벡터."""
        if expected_sha is None or hashlib.sha256(data).hexdigest() != expected_sha:
            return False, "package checksum mismatch", {}, None
        try:
            with zipfile.ZipFile(io.BytesIO(data)) as z:
                files = {n: z.read(n) for n in z.namelist()}
            manifest = json.loads(files["manifest.json"])
        except (zipfile.BadZipFile, KeyError, ValueError) as e:
            return False, f"bad package: {e!r}", {}, None
        if manifest.get("name") not in (None, self.name, GATEWAY_NAMES[self.name]):
            return False, f"package is for model {manifest.get('name')}, not {self.name}", {}, None
        for fname, sha in (manifest.get("files") or {}).items():
            if hashlib.sha256(files.get(fname, b"")).hexdigest() != sha:
                return False, f"{fname} checksum mismatch", {}, None
        if "model.json" not in files:
            return False, "model.json missing", {}, None
        if "test_vectors.json" in files:
            ok, detail = self.run_test_vectors(json.loads(files["model.json"]), json.loads(files["test_vectors.json"]))
            if not ok:
                return False, detail, {}, None
        return True, "checksums and test vectors passed", files, manifest

    def run_test_vectors(self, model: dict, vectors: dict):
        try:
            cal = vectors.get("calibration")
            runner = self.factory(model, cal) if cal is not None else self.factory(model)
            tol = vectors["tolerance"]
            for i, step in enumerate(vectors["steps"]):
                inp = step["input"]
                out = runner.check(inp["v_rest"], inp["v_load"]) if hasattr(runner, "check") else runner.update(as_step(inp))
                expected = step["expected"]
                if expected is None:
                    if out is not None:
                        return False, f"test vector {i}: output mismatch (train/serve skew)"
                    continue
                for key, want in expected.items():
                    got = None if out is None else out.get(key)
                    if got is None or not np.allclose(np.asarray(got, float), np.asarray(want, float), atol=tol):
                        return False, f"test vector {i}: '{key}' mismatch (train/serve skew)"
        except Exception as e:  # a broken package must never take the service down
            return False, f"test vectors raised {e!r}"
        return True, ""

    def install(self, files: dict) -> None:
        """incoming에 다 쓴 뒤 폴더 이름만 바꾼다. 중간에 꺼져도 반쯤 적용된 모델이 남지 않는다."""
        current, previous, incoming = self.root / "current", self.root / "previous", self.root / "incoming"
        self.root.mkdir(parents=True, exist_ok=True)
        if incoming.exists():
            shutil.rmtree(incoming)
        incoming.mkdir()
        for name, data in files.items():
            (incoming / name).write_bytes(data)
        if previous.exists():
            shutil.rmtree(previous)
        if current.exists():
            current.rename(previous)
        incoming.rename(current)

    def rollback(self) -> str | None:
        current, previous, broken = self.root / "current", self.root / "previous", self.root / "broken"
        if not previous.exists():
            return None
        if broken.exists():
            shutil.rmtree(broken)
        if current.exists():
            current.rename(broken)
        previous.rename(current)
        return self.current_version


class Ota:
    """pull 방식 OTA (계약 A). API 게이트웨이에 모델별 배포 대상을 묻고, 새 버전이면 받아서 검증하고 바꾼다.

    GET  {gateway}/ota/targets/{게이트웨이 이름}?current_version=...   404 = 대상 없음(현재 모델 유지)
    GET  target_model.download_url  → sha256_hex와 비교 → ModelSlot 검증(파일 체크섬, 테스트 벡터) → 설치/롤백
    POST {gateway}/ota/deployments  ota_deployment_v1 (success / failed / rolled_back)
    결과는 MQTT diag OTA_RESULT로도 보낸다 (report 콜백). 게이트웨이가 400(등록 안 된 버전 등)을 주면 diag에만 남긴다.
    """

    def __init__(self, root: Path, pack_id: str, http: Http | None, report, device_id: str | None = None):
        self.root = Path(root)
        self.pack_id = pack_id
        self.http = http
        self.report = report          # report(model, version, status, detail, **extra) -> MQTT diag
        self.device_id = device_id or "cellguard-edge"
        self.slots = {n: ModelSlot(self.root, n) for n in MODEL_NAMES}
        self.last_check = None
        self.last_result: dict = {}
        self.calibration_state: dict = {}

    def versions(self) -> dict:
        return {n: s.current_version for n, s in self.slots.items()}

    def gateway_version_of(self, name: str) -> str | None:
        """설치된 모델의 게이트웨이 버전. 게이트웨이로 받은 모델은 current/gateway.json에 그대로 적어 둔다."""
        slot = self.slots[name]
        try:
            v = json.loads((slot.root / "current" / "gateway.json").read_text(encoding="utf-8"))["model_version"]
            if isinstance(v, str) and v:
                return v
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return gateway_version(name, slot.current_version)

    def gateway_versions(self) -> dict:
        """{게이트웨이 이름: 게이트웨이 버전} — 설치된 모델만."""
        out = {}
        for n in MODEL_NAMES:
            v = self.gateway_version_of(n)
            if v:
                out[GATEWAY_NAMES[n]] = v
        return out

    def calibration(self):
        try:
            return json.loads((self.root / "calibration.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None

    def check_all(self) -> dict:
        """모든 모델 확인. {이름: 결과}. 하나라도 새로 적용되면 result["changed"]=True."""
        self.last_check = time.time()
        out = {}
        for name in MODEL_NAMES:
            try:
                out[name] = self.check(name)
            except (OSError, ValueError) as e:      # network down, DNS, TLS, bad JSON: keep the current model
                out[name] = {"action": "error", "detail": repr(e)[:200]}
        if self.http is not None:
            self.calibration_state = self.fetch_calibration()
        self.last_result = out
        return out

    def fetch_calibration(self) -> dict:
        """GET /packs/{pack_id}/calibration. 200이고 쓸 만한 JSON 객체일 때만 calibration.json을 바꾼다.
        {"calibration": {...}}로 감싸 오면 벗긴다. 404·오류·이상한 값이면 지금 파일을 그대로 둔다."""
        try:
            st, _, body = self.http.get(f"/packs/{urllib.parse.quote(str(self.pack_id), safe='')}/calibration")
        except OSError as e:
            return {"status": "error", "detail": repr(e)[:200]}
        if st != 200:
            return {"status": "kept", "detail": f"HTTP {st}"}
        try:
            cal = json.loads(body)
        except ValueError:
            return {"status": "kept", "detail": "not JSON"}
        if isinstance(cal, dict) and isinstance(cal.get("calibration"), dict):
            cal = {**cal["calibration"], **({"calibration_id": cal["calibration_id"]}
                                           if cal.get("calibration_id") else {})}
        if not isinstance(cal, dict):
            return {"status": "kept", "detail": "not an object"}
        try:                                   # a residual pack-normalized model must still load with it
            self.slots["residual"].runner(cal)
        except Exception as e:
            return {"status": "kept", "detail": f"rejected: {e!r}"[:200]}
        self.root.mkdir(parents=True, exist_ok=True)
        (self.root / "calibration.json").write_text(json.dumps(cal), encoding="utf-8")
        return {"status": "updated", "calibration_id": cal.get("calibration_id")}

    def check(self, name: str) -> dict:
        if self.http is None:
            return {"action": "none", "detail": "gateway_url not configured"}
        gname = GATEWAY_NAMES[name]
        current = self.gateway_version_of(name)
        query = urllib.parse.quote(current or f"{gname}-none", safe="")
        st, _, body = self.http.get(f"/ota/targets/{gname}?current_version={query}")
        if st == 404:
            return {"action": "none", "detail": "no OTA target on the gateway", "current": current}
        if st != 200:
            return {"action": "error", "detail": f"HTTP {st} on OTA target lookup"}
        try:
            info = json.loads(body)
            if not info.get("update_available"):
                return {"action": "none", "detail": "up to date", "current": current}
            tm = info["target_model"]
            target, sha, url = str(tm["model_version"]), str(tm["sha256_hex"]).lower(), str(tm["download_url"])
            size = tm.get("size_bytes")
        except (ValueError, KeyError, TypeError, AttributeError):
            return {"action": "error", "detail": "OTA target lookup did not return the expected JSON"}
        if target == current:
            return {"action": "none", "detail": "up to date", "current": current}
        st, headers, data = self.http.get_url(url)
        if st != 200:
            return self._result(name, target, "failed", f"package download HTTP {st}", current)
        for key, want in (("X-Model-Name", gname), ("X-Model-Version", target)):
            got = _header(headers, key)
            if got is not None and got != want:
                return self._result(name, target, "failed", f"download {key} {got!r} != {want!r}", current)
        if isinstance(size, int) and size != len(data):
            return self._result(name, target, "failed", f"package size {len(data)} != {size}", current)
        return self.apply(name, data, sha, target, current)

    def apply(self, name: str, data: bytes, sha: str | None, version: str | None = None,
              previous: str | None = None) -> dict:
        """version: 게이트웨이 버전 (없으면 manifest 버전에서 만든다). previous: 바꾸기 전 게이트웨이 버전."""
        slot = self.slots[name]
        previous = previous if previous is not None else self.gateway_version_of(name)
        ok, detail, files, manifest = slot.verify(data, sha)
        version = version or gateway_version(name, (manifest or {}).get("version")) or f"{GATEWAY_NAMES[name]}-unknown"
        if not ok:
            return self._result(name, version, "failed", detail, previous)
        mv = (manifest or {}).get("version")
        if mv is not None and gateway_version(name, mv) != version:
            detail += f"; manifest version {mv} (gateway {version})"
        slot.install(files)
        (slot.root / "current" / "gateway.json").write_text(json.dumps(
            {"model_name": GATEWAY_NAMES[name], "model_version": version, "sha256_hex": sha,
             "manifest_version": mv, "installed_at": _utc_iso()}), encoding="utf-8")
        try:                                   # the model must also load with the live settings
            slot.runner(self.calibration())
        except Exception as e:
            slot.rollback()
            return self._result(name, version, "rolled_back",
                                f"runner failed {e!r}; back to {self.gateway_version_of(name)}", previous)
        return self._result(name, version, "applied", detail, previous)

    def install_file(self, name: str, path: Path) -> dict:
        """서버 없이 패키지 zip 파일로 설치 (현장 설치, 시험용). 체크섬은 zip 자신으로 계산하고 파일별 체크섬과 테스트 벡터는 그대로 본다."""
        data = Path(path).read_bytes()
        return self.apply(name, data, hashlib.sha256(data).hexdigest())

    def deployment(self, name, version, status, detail, previous) -> dict:
        """ota_deployment_v1 (additionalProperties:false — 여기 있는 키만)."""
        dstatus = DEPLOY_STATUS[status]
        gname = GATEWAY_NAMES[name]
        return {"schema_version": "ota_deployment_v1",
                "deployment_id": f"{self.device_id}:{gname}:{version}:{dstatus}:{int(time.time() * 1000)}",
                "device_id": self.device_id, "model_name": gname, "model_version": version,
                "previous_version": previous, "status": dstatus, "deployed_at": _utc_iso(),
                "error_message": None if dstatus == "success" else str(detail)[:500]}

    def _result(self, name, version, status, detail, previous=None) -> dict:
        body = self.deployment(name, version, status, detail, previous)
        post = None
        if self.http is not None:
            try:
                post = self.http.post_json("/ota/deployments", body)
            except OSError as e:
                post = f"error {e!r}"[:120]
        note = {201: "recorded", 200: "duplicate", 400: "rejected by gateway (unregistered version?) - diag only",
                401: "token rejected", 403: "token rejected"}.get(post) if isinstance(post, int) else None
        out = {"action": status, "version": version, "detail": detail, "previous": previous,
               "deployment_status": body["status"], "deployment_id": body["deployment_id"],
               "report_http": post, "report_note": note}
        if self.report:
            self.report(name, version, status, detail, previous=previous, deployment_id=body["deployment_id"],
                        report_http=post, report_note=note)
        return out


def _utc_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


# =========================================================================== detection
CLASS_TO_FAULT = {"esr": "ESR", "leak": "LEAK", "heat": "HEAT"}


class Detector:
    """모델 출력 → 확정된 이상 판정. 순수 로직이라 단독 시험이 된다.

    - ② residual: 셀 경보가 confirm_steps번 이어지면 확정. 점수 중 온도 몫이 크면 HEAT, 아니면 ANOMALY
    - ③ classifier: 같은 고장 클래스가 confirm_windows번 이어지고 확률 >= min_prob 이면 확정 (report_classes만)
      멀티레이블 모델(classifier_type=multilabel)은 셀·고장마다 따로 센다. labels에 그 고장이
      confirm_windows번 이어지면 확정 (확률 기준은 모델 파일의 thresholds라 min_prob는 쓰지 않는다).
      한 셀에 누설과 과열이 같이 확정될 수 있다
    - load_esr: 부하 측정 한 번의 경보로 바로 확정 (측정이 드물다)
    해제: 경보가 clear_steps번 연속으로 없을 때. 같은 (모델, 셀)은 해제 전까지 다시 보고하지 않는다
    (멀티레이블은 같은 (셀, 고장)).
    """

    def __init__(self, cfg: dict):
        self.res_confirm = int(cfg.get("ai_residual_confirm_steps", 3))
        self.cls_confirm = int(cfg.get("ai_classifier_confirm_windows", 3))
        self.min_prob = float(cfg.get("ai_classifier_min_prob", 0.6))
        self.report_classes = set(cfg.get("ai_classifier_report", ["leak", "heat"]))
        self.clear_steps = int(cfg.get("ai_clear_steps", 10))
        self.esr_hold_s = float(cfg.get("ai_load_esr_hold_s", 60))
        self.reset()

    def reset(self):
        self.res_run = np.zeros(4, int)
        self.res_quiet = np.zeros(4, int)
        self.res_active = [False] * 4
        self.cls_run = [0] * 4
        self.cls_last = [None] * 4
        self.cls_quiet = [0] * 4
        self.cls_active = [None] * 4
        self.cls_multi = {}                 # (셀 0~3, 고장) → [연속 수, 조용한 수, 확정 여부]  멀티레이블용
        self.esr_active_until = [0.0] * 4
        self.esr_active = [False] * 4
        self.res_label = [None] * 4         # 확정된 ② 판정의 종류 (해제 이벤트에 그대로 싣는다)

    def residual(self, out: dict) -> list[dict]:
        events = []
        alarm = np.asarray(out["alarm"], bool)
        for k in range(4):
            if alarm[k]:
                self.res_run[k] += 1
                self.res_quiet[k] = 0
                if not self.res_active[k] and self.res_run[k] >= self.res_confirm:
                    self.res_active[k] = True
                    heat = float(out["score_t"][k]) >= float(out["score_v"][k])
                    self.res_label[k] = "HEAT" if heat else "ANOMALY"
                    events.append({"model": "residual", "event": "detected", "cell": k + 1,
                                   "fault_type": self.res_label[k], **self._scores(out, k)})
            else:
                self.res_run[k] = 0
                self.res_quiet[k] += 1
                if self.res_active[k] and self.res_quiet[k] >= self.clear_steps:
                    self.res_active[k] = False
                    events.append({"model": "residual", "event": "cleared", "cell": k + 1,
                                   "fault_type": self.res_label[k] or "ANOMALY", **self._scores(out, k)})
                    self.res_label[k] = None
        return events

    @staticmethod
    def _scores(out, k) -> dict:
        return {key: round(float(out[key][k]), 3) for key in ("score", "score_v", "score_t")}

    def classifier(self, out: dict | None) -> list[dict]:
        events = []
        if out is None:
            return events
        if out.get("classifier_type") == "multilabel":
            return self._classifier_multi(out)
        probs = np.asarray(out["probs"], float)
        for k, label in enumerate(out["label"]):
            p = float(probs[k].max())
            fault = label if label in self.report_classes and p >= self.min_prob else None
            if fault is not None and fault == self.cls_last[k]:
                self.cls_run[k] += 1
            else:
                self.cls_run[k] = 1 if fault else 0
            self.cls_last[k] = fault
            if fault:
                self.cls_quiet[k] = 0
                if self.cls_active[k] != fault and self.cls_run[k] >= self.cls_confirm:
                    self.cls_active[k] = fault
                    events.append({"model": "classifier", "event": "detected", "cell": k + 1,
                                   "fault_type": CLASS_TO_FAULT[fault], "class": fault, "prob": round(p, 3),
                                   "probs": [round(float(x), 3) for x in probs[k]]})
            else:
                self.cls_quiet[k] += 1
                if self.cls_active[k] and self.cls_quiet[k] >= self.clear_steps:
                    c = self.cls_active[k]
                    events.append({"model": "classifier", "event": "cleared", "cell": k + 1, "class": c,
                                   "fault_type": CLASS_TO_FAULT[c], "prob": self._class_prob(out, k, c),
                                   "probs": [round(float(x), 3) for x in probs[k]]})
                    self.cls_active[k] = None
        return events

    @staticmethod
    def _class_prob(out, k, c):
        classes = list(out.get("classes") or [])
        if c not in classes:
            return None
        return round(float(np.asarray(out["probs"], float)[k][classes.index(c)]), 3)

    def _classifier_multi(self, out: dict) -> list[dict]:
        events = []
        probs = np.asarray(out["probs"], float)
        classes = list(out["classes"])
        for k, labels in enumerate(out["labels"]):
            for fault in sorted(self.report_classes & set(classes)):
                st = self.cls_multi.setdefault((k, fault), [0, 0, False])
                if fault in labels:
                    st[0] += 1
                    st[1] = 0
                    if not st[2] and st[0] >= self.cls_confirm:
                        st[2] = True
                        events.append({"model": "classifier", "event": "detected", "cell": k + 1,
                                       "fault_type": CLASS_TO_FAULT[fault], "class": fault,
                                       "prob": round(float(probs[k][classes.index(fault)]), 3),
                                       "probs": [round(float(x), 3) for x in probs[k]]})
                else:
                    st[0] = 0
                    st[1] += 1
                    if st[2] and st[1] >= self.clear_steps:
                        st[2] = False
                        events.append({"model": "classifier", "event": "cleared", "cell": k + 1, "class": fault,
                                       "fault_type": CLASS_TO_FAULT[fault],
                                       "prob": round(float(probs[k][classes.index(fault)]), 3),
                                       "probs": [round(float(x), 3) for x in probs[k]]})
        return events

    def active_classifier(self) -> dict:
        """셀별로 확정 중인 ③ 고장 (상태 표시용). 멀티레이블은 '+'로 이어서 보여준다."""
        out = {str(k + 1): c for k, c in enumerate(self.cls_active) if c}
        for k in range(4):
            on = sorted(f for (c, f), st in self.cls_multi.items() if c == k and st[2])
            if on:
                out[str(k + 1)] = "+".join(on)
        return out

    def load_esr(self, out: dict, now: float) -> list[dict]:
        events = self.load_esr_expire(now)
        if not out.get("valid"):
            return events
        z = np.asarray(out["z"], float)
        for k in np.flatnonzero(np.asarray(out["alarm"], bool)):
            if not self.esr_active[k]:
                self.esr_active[k] = True
                events.append({"model": "load_esr", "event": "detected", "cell": int(k) + 1, "fault_type": "ESR",
                               "z": round(float(z[k]), 3), "z_all": [round(float(x), 3) for x in z]})
            self.esr_active_until[k] = now + self.esr_hold_s
        return events

    def load_esr_expire(self, now: float) -> list[dict]:
        """경보 없이 esr_hold_s가 지난 셀은 해제 (부하 측정이 드물어 시간으로 해제한다)."""
        events = []
        for k in range(4):
            if self.esr_active[k] and now >= self.esr_active_until[k]:
                self.esr_active[k] = False
                events.append({"model": "load_esr", "event": "cleared", "cell": k + 1, "fault_type": "ESR"})
        return events


class AiEngine(threading.Thread):
    """측정을 큐로 받아 별도 스레드에서 추론한다 (UART 수신 스레드를 막지 않는다).

    feed_sample(): CGT 1초 측정마다,  feed_loaded(): CGP 부하 측정마다,  reload(): OTA 적용 뒤.
    판정은 on_event(event_dict)로 넘긴다 (Edge가 ground truth를 붙여 MQTT로 보고).
    """

    REST_MAX_GAP_MS = 3000

    def __init__(self, ota: Ota, cfg: dict, on_event, log=print):
        super().__init__(daemon=True, name="ai")
        self.ota, self.cfg, self.on_event, self.log = ota, cfg, on_event, log
        self.q: queue.Queue = queue.Queue(maxsize=600)
        self.detector = Detector(cfg)
        self.runners: dict = {}
        self.versions: dict = {}
        self.gateway_versions: dict = {}
        self.need_reload = True
        self.last_rest = None          # (nano_ms, v[4]) of the latest rest CGT
        self.stats = {"samples": 0, "loaded": 0, "dropped": 0, "errors": 0, "detections": 0, "busy_ms": 0.0}
        self.last_error = None
        self.last_out: dict = {}

    # -- producer side (any thread)
    def feed_sample(self, step: dict, nano_ms: int | None):
        self._put(("cgt", step, nano_ms))

    def feed_loaded(self, v_load, nano_ms: int, direction: str, esr_mask: int):
        self._put(("cgp", v_load, nano_ms, direction, esr_mask))

    def reload(self):
        self._put(("reload",))

    def _put(self, item):
        try:
            self.q.put_nowait(item)
        except queue.Full:
            self.stats["dropped"] += 1

    # -- worker
    def _load(self):
        self.need_reload = False
        cal = self.ota.calibration()
        runners, versions = {}, {}
        for name, slot in self.ota.slots.items():
            try:
                r = slot.runner(cal)
            except Exception as e:
                self.last_error = f"{name}: {e!r}"
                r = None
            if r is not None:
                runners[name] = r
                versions[name] = slot.current_version
        self.runners, self.versions = runners, versions
        self.gateway_versions = {n: self.ota.gateway_version_of(n) for n in runners}
        self.detector.reset()
        self.log(f"AI models loaded: {versions or 'none'}")

    def run(self):
        while True:
            item = self.q.get()
            try:
                if item[0] == "reload" or self.need_reload:
                    self._load()
                    if item[0] == "reload":
                        continue
                t0 = time.perf_counter()
                if item[0] == "cgt":
                    self._sample(item[1], item[2])
                elif item[0] == "cgp":
                    self._loaded(*item[1:])
                self.stats["busy_ms"] = round(0.9 * self.stats["busy_ms"] + 0.1 * (time.perf_counter() - t0) * 1000, 2)
            except Exception as e:      # one bad sample must not kill inference
                self.stats["errors"] += 1
                self.last_error = repr(e)[:300]

    def _emit(self, events):
        for ev in events:
            ev["version"] = self.versions.get(ev["model"])
            ev["gateway_model"] = GATEWAY_NAMES.get(ev["model"])
            ev["gateway_version"] = self.gateway_versions.get(ev["model"]) or gateway_version(ev["model"], ev["version"])
            thr = getattr(self.runners.get(ev["model"]), "threshold", None)
            if thr is not None:
                ev.setdefault("threshold", float(thr))
            if ev["event"] == "detected":
                self.stats["detections"] += 1
            self.on_event(ev)

    def _sample(self, step: dict, nano_ms):
        self.stats["samples"] += 1
        if "load_esr" in self.runners:
            self._emit(self.detector.load_esr_expire(time.monotonic()))
        v = step["v"]
        if nano_ms is not None and not step["charge"] and not step["discharge"] and np.isfinite(v).all():
            self.last_rest = (int(nano_ms), np.array(v, float))
        r = self.runners.get("residual")
        if r is not None:
            out = r.update(step)
            self.last_out["residual"] = {"score": [round(float(x), 2) for x in out["score"]],
                                         "threshold": r.threshold}
            self._emit(self.detector.residual(out))
        c = self.runners.get("classifier")
        if c is not None:
            out = c.update(step)
            if out is not None:
                self.last_out["classifier"] = {"label": out["label"], "labels": out.get("labels")}
            self._emit(self.detector.classifier(out))

    def _loaded(self, v_load, nano_ms, direction, esr_mask):
        self.stats["loaded"] += 1
        chk = self.runners.get("load_esr")
        if chk is None or self.last_rest is None:
            return
        rest_ms, v_rest = self.last_rest
        gap = int(nano_ms) - rest_ms
        if gap < 0 or gap > self.REST_MAX_GAP_MS:
            return
        out = chk.check(v_rest, v_load)
        self.last_out["load_esr"] = {"z": [round(float(x), 2) for x in out["z"]], "rest_gap_ms": gap}
        events = self.detector.load_esr(out, time.monotonic())
        for ev in events:
            ev.update(direction=direction, esr_mask=esr_mask, rest_gap_ms=gap)
        self._emit(events)

    def status(self) -> dict:
        return {"models": self.versions, "stats": dict(self.stats), "last_error": self.last_error,
                "queue": self.q.qsize(), "last": self.last_out,
                "active": {"residual": [k + 1 for k in range(4) if self.detector.res_active[k]],
                           "classifier": self.detector.active_classifier()}}


def step_from_cgt(t: float, cells_mv, temps_c, temp_quality, voltage_valid: bool, charge: bool, drain: bool,
                  current_a=None) -> dict:
    """CGT 한 줄 → 추론 입력. MLOps step_from_record(normalized_sample_v1)와 같은 규칙:
    전압 품질이 VALID가 아니면 전압 전부 NaN, 온도는 셀별 품질이 VALID일 때만,
    전류는 current_quality가 VALID일 때만 (호출하는 쪽이 VALID일 때만 current_a를 넘긴다. 아니면 NaN).
    모델은 model.json의 use_current가 참일 때만 전류를 읽는다 (지금 배포된 모델은 모두 False)."""
    v = np.array([np.nan if (c is None or not voltage_valid) else c / 1000.0 for c in (cells_mv or [None] * 4)])
    temp = np.array([t_ if (t_ is not None and q == "VALID") else np.nan for t_, q in zip(temps_c, temp_quality)],
                    dtype=float)
    i = float(current_a) if current_a is not None and np.isfinite(current_a) else np.nan
    return {"t": float(t), "v": v, "i": i, "temp": temp, "charge": bool(charge), "discharge": bool(drain)}
