"""3.1.0 스펙 정렬 시험 (하드웨어 없이): ai_prediction_v1(B), telemetry(C), INA219(D), residual 보호(E),
fault_event_v1 정렬, ADR-007 5 Hz 저장, MQTT TLS 최소 버전. 내보내는 메시지는 schemas/*.json으로 검사한다.
"""
import hashlib
import json
import sqlite3
import ssl
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

EDGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EDGE))
sys.path.insert(0, str(Path(__file__).resolve().parent))
for _m in ("fcntl", "termios"):
    sys.modules.setdefault(_m, types.ModuleType(_m))
import cellguard_edge as ce  # noqa: E402
import cg_ai  # noqa: E402
import cg_current  # noqa: E402
import schema_check  # noqa: E402

FIX = Path(__file__).resolve().parent / "fixtures"
CGT = ["CGT", "5", "12000", "600", "610", "605", "598", "2500", "2510", "2490", "2505",
       "1", "0", "1", "0", "0", "0", "0", "0", "0", "0", "0", "0"]


def make_edge(tmp_path, **cfg):
    c = dict(ce.DEFAULT_CONFIG, data_dir=str(tmp_path / "data"), models_dir=str(tmp_path / "models"),
             gateway_url="", mqtt_secrets=str(tmp_path / "none.env"), **cfg)
    e = ce.Edge(c, passive=False)
    e.early = None
    return e


def sent(edge, kind, schema=None):
    edge.outbox.flush()
    out = [json.loads(p) for _, t, p in edge.outbox.fetch(0, 10_000) if t.endswith("/" + kind)]
    return [x for x in out if schema is None or x["schema_version"] == schema]


class FakeNano:
    def __init__(self, reply=(True, "NONE")):
        self.cmds, self.reply = [], reply

    def command(self, name, *args, timeout=0.8, tries=3):
        self.cmds.append((name, *args))
        return self.reply

    def sync(self):
        pass


def install_all(e):
    for n in cg_ai.MODEL_NAMES:
        assert e.ota.install_file(n, FIX / f"{n}-v1.zip")["action"] == "applied"
    e.ai._load()


# --------------------------------------------------------------------------- B: ai_prediction_v1
def test_ai_prediction_for_every_model_and_transition(tmp_path):
    e = make_edge(tmp_path)
    install_all(e)
    eng = e.ai
    evs = [{"model": "residual", "event": "detected", "cell": 1, "fault_type": "HEAT",
            "score": 9.0, "score_v": 1.0, "score_t": 9.0},
           {"model": "residual", "event": "cleared", "cell": 1, "fault_type": "HEAT",
            "score": 0.5, "score_v": 0.2, "score_t": 0.5},
           {"model": "classifier", "event": "detected", "cell": 2, "fault_type": "LEAK", "class": "leak",
            "prob": 0.91, "probs": [0.05, 0.03, 0.91, 0.01]},
           {"model": "classifier", "event": "cleared", "cell": 2, "fault_type": "LEAK", "class": "leak", "prob": 0.1},
           {"model": "load_esr", "event": "detected", "cell": 3, "fault_type": "ESR", "z": 6.0,
            "z_all": [0, 0, 6.0, 0]},
           {"model": "load_esr", "event": "cleared", "cell": 3, "fault_type": "ESR"}]
    eng._emit([dict(x) for x in evs])
    preds = sent(e, "events", "ai_prediction_v1")
    assert len(preds) == 6
    for p in preds:
        schema_check.check(p, "ai_prediction_v1")
        assert 0.0 <= p["anomaly_score"] <= 1.0
        assert p["device_id"] == e.cfg["device_id"] and p["run_id"] == e.run_id
        assert p["prediction_id"].startswith(f"{e.run_id}:ai:{p['stage']}:c{p['cell_id']}:")
    assert [(p["model_name"], p["model_version"], p["stage"], p["is_anomaly"], p["predicted_fault_type"])
            for p in preds] == [
        ("residual", "residual-v1", "residual", True, "HEAT"), ("residual", "residual-v1", "residual", False, "NONE"),
        ("fault_classifier", "fault_classifier-v1", "classifier", True, "LEAK"),
        ("fault_classifier", "fault_classifier-v1", "classifier", False, "NONE"),
        ("load_classifier", "load_classifier-v1", "load_check", True, "ESR"),
        ("load_classifier", "load_classifier-v1", "load_check", False, "NONE")]
    assert preds[2]["anomaly_score"] == 0.91 and preds[2]["probability"] == 0.91
    thr = eng.runners["residual"].threshold
    assert preds[0]["anomaly_score"] == round(9.0 / (9.0 + thr), 4) and preds[0]["threshold"] == thr
    assert preds[0]["scores"] == {"score": 9.0, "score_v": 1.0, "score_t": 9.0}
    assert all(k in preds[0] for k in ("pack_id", "match", "protection_requested", "event"))
    # TRIPPED / OBSERVABLE fault events are still there, besides the predictions
    assert [x["event_type"] for x in sent(e, "events", "fault_event_v1")] == ["OBSERVABLE", "OBSERVABLE",
                                                                               "OBSERVABLE"]


def test_ai_prediction_can_be_switched_off(tmp_path):
    e = make_edge(tmp_path, ai_predictions=False)
    e._on_ai_event({"model": "classifier", "event": "detected", "cell": 1, "fault_type": "HEAT", "prob": 0.9})
    assert sent(e, "events", "ai_prediction_v1") == []


def test_detector_cleared_events_carry_type_and_scores():
    d = cg_ai.Detector({"ai_residual_confirm_steps": 1, "ai_clear_steps": 1, "ai_load_esr_hold_s": 10})
    hot = {"alarm": [True, False, False, False], "score": [9.0, 0, 0, 0], "score_v": [1.0, 0, 0, 0],
           "score_t": [9.0, 0, 0, 0]}
    quiet = {"alarm": [False] * 4, "score": [0.4, 0, 0, 0], "score_v": [0.1, 0, 0, 0], "score_t": [0.4, 0, 0, 0]}
    assert d.residual(hot)[0]["fault_type"] == "HEAT"
    cl, = d.residual(quiet)
    assert cl == {"model": "residual", "event": "cleared", "cell": 1, "fault_type": "HEAT",
                  "score": 0.4, "score_v": 0.1, "score_t": 0.4}
    z = {"valid": True, "z": np.array([0, 0, 6.0, 0]), "alarm": np.array([False, False, True, False])}
    assert [x["event"] for x in d.load_esr(z, 100.0)] == ["detected"]
    assert d.load_esr(z, 105.0) == []                       # still on: hold extended
    assert d.load_esr_expire(112.0) == []
    cl, = d.load_esr_expire(115.1)
    assert (cl["event"], cl["cell"], cl["fault_type"]) == ("cleared", 3, "ESR")
    assert [x["event"] for x in d.load_esr(z, 120.0)] == ["detected"]     # a new episode


def test_step_from_cgt_takes_valid_current_only():
    s = cg_ai.step_from_cgt(1.0, [500] * 4, [25.0] * 4, ["VALID"] * 4, True, True, False, 0.42)
    assert s["i"] == 0.42
    s = cg_ai.step_from_cgt(1.0, [500] * 4, [25.0] * 4, ["VALID"] * 4, True, True, False, None)
    assert np.isnan(s["i"])


# --------------------------------------------------------------------------- C: telemetry
class FakeCurrent:
    enabled = True

    def __init__(self, value=0.385, quality="VALID"):
        self.value, self.quality = value, quality

    def reading(self, now=None):
        return self.value, self.quality

    def status(self):
        return {"state": "ok"}


def test_telemetry_sample_matches_schema_with_new_fields(tmp_path):
    e = make_edge(tmp_path)
    install_all(e)
    e.current = FakeCurrent()
    e.tel.firmware = "0.2.0-RUNTIME"
    e._frame(CGT)
    tel, = sent(e, "telemetry")
    schema_check.check(tel, "normalized_sample_v1")
    assert tel["model_ver"] == {"residual": "residual-v1", "fault_classifier": "fault_classifier-v1",
                                "load_classifier": "load_classifier-v1"}
    assert tel["record_status"] == "OK" and tel["firmware_version"] == "0.2.0-RUNTIME"
    assert tel["hardware_revision"] == e.cfg["hardware_revision"]
    assert (tel["pack_current_a"], tel["current_quality"]) == (0.385, "VALID")
    assert "fault_modeled_applied" in tel and tel["fault_modeled_applied"] is None
    kind, step, _ = e.ai.q.get_nowait()
    assert kind == "cgt" and step["i"] == 0.385                 # VALID current goes to the AI too


def test_telemetry_missing_voltage_and_stale_current(tmp_path):
    e = make_edge(tmp_path, ai_enabled=False)
    e.current = FakeCurrent(None, "MISSING")
    bad = list(CGT)
    bad[21] = "1"                                               # vq: ADC saturated
    e._frame(bad)
    tel, = sent(e, "telemetry")
    schema_check.check(tel, "normalized_sample_v1")
    assert tel["record_status"] == "MISSING_TELEMETRY" and tel["model_ver"] is None
    assert (tel["pack_current_a"], tel["current_quality"]) == (None, "MISSING")


def test_compound_fault_request_is_schema_valid(tmp_path):
    e = make_edge(tmp_path, ai_enabled=False)
    e.fault_req = {"type": "COMPOUND", "active": True, "purpose": "injection",
                   "faults": [{"type": "HEAT", "cell_id": 2}, {"type": "LEAK", "cell_id": 3}]}   # pre-3.1 shape
    e._frame(CGT)
    tel, = sent(e, "telemetry")
    schema_check.check(tel, "normalized_sample_v1")
    assert tel["fault_requested"]["type"] == "HEAT" and tel["fault_requested"]["cell_id"] == 2
    assert len(tel["fault_requested"]["faults"]) == 2


# --------------------------------------------------------------------------- fault_event_v1
def test_emitted_fault_events_match_schema(tmp_path):
    e = make_edge(tmp_path)
    e._frame(["CGE", "7", "5000", "HEAT_START", "2", "32", "32", "OK"])
    e._frame(["CGE", "8", "6000", "TRIP", "0", "0", "0", "OVER_TEMP"])
    e._frame(["CGE", "9", "7000", "BOOT", "0", "0", "0", "POWER_ON"])
    e._on_ai_event({"model": "classifier", "event": "detected", "cell": 2, "fault_type": "HEAT", "prob": 0.9})
    e.fault_event("TRIPPED", "ANOMALY", 9, {})               # sanitised: not in the enum -> NONE, bad cell -> null
    evs = sent(e, "events", "fault_event_v1")
    assert [x["event_type"] for x in evs] == ["COMMANDED", "TRIPPED", "BOOT", "OBSERVABLE", "TRIPPED"]
    for x in evs:
        schema_check.check(x, "fault_event_v1")
    assert (evs[-1]["fault_type"], evs[-1]["cell_id"]) == ("NONE", None)


def test_collector_fault_event_matches_schema():
    """cg_collector/events.py now writes device_id + occurred_at (gateway-required)."""
    src = (EDGE.parent / "cg_collector" / "events.py").read_text(encoding="utf-8")
    assert '"device_id": ctx.device_id' in src and '"occurred_at": ts' in src
    rec = {"schema_version": "fault_event_v1", "device_id": "cellguard-001", "run_id": "r1", "scenario_id": "s",
           "event_id": "r1-e00001", "event_type": "COMMANDED", "fault_type": "ESR", "cell_id": 2,
           "occurred_at": "2026-12-01T00:00:00.000Z", "timestamp_utc": "2026-12-01T00:00:00.000Z", "t_sim_s": 1.0,
           "requested_value": 1, "commanded_value": 1, "applied_value": None, "duration_s": None,
           "physical_fault_verified": False, "evidence": {}, "source": "measured_fault_injection",
           "scenario_domain": "measured_hardware"}
    schema_check.check(rec, "fault_event_v1")
    rec.pop("device_id")
    assert schema_check.errors(rec, schema_check.load("fault_event_v1"))


# --------------------------------------------------------------------------- E: residual protection
def residual_hit(cell=2, label="HEAT"):
    return {"model": "residual", "event": "detected", "cell": cell, "fault_type": label,
            "score": 9.0, "score_v": 1.0, "score_t": 9.0, "threshold": 5.0}


@pytest.mark.parametrize("mode,phase", [("collect", "charge"), ("fault", "compound"), ("hold", "hold"),
                                        ("discharge", "drain")])
def test_residual_anomaly_stops_the_test(tmp_path, mode, phase):
    e = make_edge(tmp_path)
    e.nano = FakeNano()
    e.running_mode, e.phase = mode, phase
    e._on_ai_event(residual_hit())
    assert e.protect_hit is not None
    # the classifier saying "normal" (cleared) must not cancel ②
    e._on_ai_event({"model": "classifier", "event": "cleared", "cell": 2, "fault_type": "HEAT", "class": "heat"})
    assert e.protect_hit is not None
    with pytest.raises(ce.Paused):
        e._ai_protect()
    assert ("OFF",) in e.nano.cmds and e.pause_reason == "AI_RESIDUAL_PROTECT"
    assert e.pause_until > time.monotonic() + 200
    stop, = [d for d in sent(e, "diagnostics") if d["kind"] == "AI_PROTECT_STOP"]
    assert stop["details"]["stopped_mode"] == mode and stop["details"]["scores"]["score_t"] == 9.0
    tripped, = [x for x in sent(e, "events", "fault_event_v1") if x["event_type"] == "TRIPPED"]
    schema_check.check(tripped, "fault_event_v1")
    assert tripped["details"]["cause"] == "AI_PROTECT" and (tripped["fault_type"], tripped["cell_id"]) == ("HEAT", 2)
    pred, = [p for p in sent(e, "events", "ai_prediction_v1") if p["is_anomaly"]]
    assert pred["protection_requested"] is True


def test_residual_anomaly_label_maps_to_none(tmp_path):
    e = make_edge(tmp_path)
    e.nano = FakeNano()
    e.running_mode, e.phase = "collect", "hold"
    e._on_ai_event(residual_hit(label="ANOMALY"))
    with pytest.raises(ce.Paused):
        e._ai_protect()
    tripped, = [x for x in sent(e, "events", "fault_event_v1") if x["event_type"] == "TRIPPED"]
    assert tripped["fault_type"] == "NONE" and tripped["details"]["fault_label"] == "ANOMALY"


@pytest.mark.parametrize("setup,expect", [
    (lambda e: setattr(e, "phase", "passive") or setattr(e, "running_mode", "passive"), "recorded_only"),
    (lambda e: e.cfg.update(ai_residual_protect=False), "disabled"),
    (lambda e: setattr(e, "fault_req", {"type": "LEAK", "cell_id": 2, "active": True, "purpose": "balance"})
     or e._record_truth("LEAK", [2], time.monotonic()), "ignored_balance"),
])
def test_residual_protection_not_triggered(tmp_path, setup, expect):
    e = make_edge(tmp_path)
    e.running_mode, e.phase = "collect", "charge"
    setup(e)
    e._on_ai_event(residual_hit(label="LEAK"))
    assert e.protect_hit is None
    det, = [d for d in sent(e, "diagnostics") if d["kind"] == "AI_DETECTION"]
    assert det["details"]["protection"] == expect


def test_demo_keeps_cutoff_path(tmp_path):
    e = make_edge(tmp_path)
    ep = {"id": "r:d00001", "applied": [], "detections": [], "skipped": [], "plan": {}, "t0": time.monotonic()}
    e.episode, e.demo = ep, {"ep": ep, "hit": None, "cut": None}
    e.running_mode, e.phase = "demo", "demo_operating"
    e._on_ai_event(residual_hit())
    assert e.demo["hit"] is not None and e.protect_hit is None          # AI_CUTOFF -> HOST_TRIP, not the soft stop


# --------------------------------------------------------------------------- D: INA219
class FakeBus:
    def __init__(self, shunt=0, bus=(600 * 4 // 4) << 3, fail=False):
        self.regs = {0: 0x399F, 1: shunt & 0xFFFF, 2: bus, 4: 0, 5: 0}
        self.fail, self.writes, self.closed = fail, [], False

    def read_i2c_block_data(self, addr, reg, n):
        assert addr == 0x40
        if self.fail:
            raise OSError(121, "Remote I/O error")
        v = self.regs[reg]
        return [v >> 8, v & 0xFF]

    def write_i2c_block_data(self, addr, reg, data):
        self.writes.append((reg, data))
        self.regs[reg] = (data[0] << 8) | data[1]

    def close(self):
        self.closed = True


def sampler(bus, clock, **cfg):
    return cg_current.CurrentSampler(dict({"ina219_address": "0x40"}, **cfg), smbus_factory=lambda n: bus,
                                     clock=lambda: clock[0])


def test_ina219_config_calibration_and_sign():
    bus, clock = FakeBus(shunt=3850), [100.0]                   # 38.5 mV over 0.1 ohm = 0.385 A
    s = sampler(bus, clock)
    assert s.reading() == (None, "MISSING")                     # nothing measured yet
    s.poll_once()
    assert (0, [0x09, 0x9F]) in bus.writes and (5, [0x20, 0x00]) in bus.writes
    assert s.reading() == (0.385, "VALID")
    clock[0] += 0.6
    assert s.reading() == (None, "MISSING")                     # older than 0.5 s
    bus.regs[1] = (-2000) & 0xFFFF                              # discharging
    s.poll_once()
    assert s.reading() == (-0.2, "VALID")
    flipped = sampler(FakeBus(shunt=3850), clock, ina219_sign=-1)
    flipped.poll_once()
    assert flipped.reading()[0] == -0.385
    json.dumps(s.status())


def test_ina219_out_of_range_error_and_reconfig():
    bus, clock = FakeBus(shunt=7995), [0.0]
    s = sampler(bus, clock)
    s.poll_once()
    assert s.reading() == (None, "OUT_OF_RANGE")
    bus.regs[1], bus.regs[0] = 100, 0x399F                      # the chip reset to its power-on config
    clock[0] += cg_current.CONFIG_CHECK_S + 1
    s.poll_once()
    assert s.counters["reconfigured"] == 1 and bus.regs[0] == cg_current.CONFIG
    assert s.reading() == (0.01, "VALID")
    bus.fail = True
    for _ in range(cg_current.REOPEN_AFTER_ERRORS):
        s.poll_once()
    assert s.reading() == (None, "I2C_ERROR") and bus.closed   # closed to reopen later; service keeps going


def test_ina219_unavailable_and_disabled():
    clock = [0.0]

    def no_bus(n):
        raise FileNotFoundError("/dev/i2c-1")

    s = cg_current.CurrentSampler({}, smbus_factory=no_bus, clock=lambda: clock[0])
    s.poll_once()
    assert s.reading() == (None, "INA219_UNAVAILABLE") and "i2c-1" in s.status()["last_error"]
    off = cg_current.CurrentSampler({"ina219_enabled": False})
    assert off.reading() == (None, "INA219_UNAVAILABLE")


def test_status_exposes_current(tmp_path):
    e = make_edge(tmp_path, ai_enabled=False)
    e.current = FakeCurrent()
    e._frame(CGT)
    st = e._status_dict()
    assert st["current"]["current_a"] == 0.385 and st["current"]["quality"] == "VALID"
    assert e._status_dict(brief=True)["current_a"] == 0.385
    json.dumps(st)


# --------------------------------------------------------------------------- ADR-007 5 Hz
def cgm(seq, ms, v=600, t=2500):
    return ["CGM", str(seq), str(ms), *[str(v + k) for k in range(4)], *[str(t)] * 3, "-32768",
            "0", "0", "1", "0"]


def test_raw5hz_store_and_aggregate(tmp_path):
    e = make_edge(tmp_path, ai_enabled=False, raw5hz_enabled=True)
    for i in range(11):                                        # 5 Hz: 0.0 .. 2.0 s
        e._frame(cgm(i, 10_000 + 200 * i, v=600 + i))
    e._frame(["CGM", "1", "2"])                                # malformed: counted, not stored
    e.raw5.flush()
    db = sqlite3.connect(str(tmp_path / "data" / "raw5hz.sqlite3"))
    assert db.execute("SELECT COUNT(*) FROM raw5hz").fetchone()[0] == 11
    rows = db.execute("SELECT bucket, n, v_mean, t_max FROM raw5hz_1s ORDER BY bucket").fetchall()
    assert [(b, n) for b, n, *_ in rows] == [(10, 5), (11, 5)]   # the last bucket is still open
    assert json.loads(rows[0][2])[0] == 602.0 and json.loads(rows[0][3])[3] is None   # -32768 excluded
    assert e.raw5.status()["bad_frames"] == 1


def test_raw5hz_stream_unsupported_is_reported_once(tmp_path):
    e = make_edge(tmp_path, ai_enabled=False, raw5hz_enabled=True)
    e.nano = FakeNano((False, "UNKNOWN_CMD"))
    e._stream(True)
    e._stream(False)
    assert e.nano.cmds == [("STREAM", 1)]
    assert [d["kind"] for d in sent(e, "diagnostics")] == ["RAW5HZ_UNSUPPORTED"]
    e2 = make_edge(tmp_path / "b", ai_enabled=False)            # disabled (default): never asks
    e2.nano = FakeNano()
    e2._stream(True)
    assert e2.nano.cmds == []


# --------------------------------------------------------------------------- MQTT TLS
@pytest.mark.parametrize("want,expect", [("1.3", "1.3"), ("1.2", "1.2"), ("1.1", "1.2"), ("bogus", "1.2")])
def test_mqtt_tls_minimum(want, expect):
    if expect == "1.3" and not getattr(ssl, "HAS_TLSv1_3", False):
        expect = "1.2"
    ctx, got, note = ce.mqtt_tls_context({"mqtt_tls_min": want, "mqtt_ca": ""})
    assert got == expect
    assert ctx.minimum_version == (ssl.TLSVersion.TLSv1_3 if got == "1.3" else ssl.TLSVersion.TLSv1_2)
    assert ctx.verify_mode == ssl.CERT_REQUIRED and ctx.check_hostname
    assert (note is None) == (want in ("1.2", "1.3") and got == want)


def test_default_config():
    c = ce.DEFAULT_CONFIG
    assert c["mqtt_tls_min"] == "1.3" and c["gateway_url"] == "https://cellguard.misakachan.moe/api/v1"
    assert c["ina219_enabled"] and c["ina219_address"] == 0x40 and c["ina219_shunt_ohm"] == 0.1
    assert c["ai_residual_protect"] and not c["raw5hz_enabled"] and "mlops_url" not in c
    assert ce.VERSION == "3.1.0"


def test_ina219_software_average_over_single_conversions():
    class SeqBus(FakeBus):
        def __init__(self, seq):
            super().__init__(shunt=0)
            self.seq = list(seq)

        def read_i2c_block_data(self, addr, reg, n):
            if reg == 1:
                v = self.seq.pop(0) & 0xFFFF
                return [v >> 8, v & 0xFF]
            return super().read_i2c_block_data(addr, reg, n)

    bus, clock = SeqBus([100, 300, 200, 200, 100, 300, 200, 200]), [100.0]
    s = sampler(bus, clock)
    s.poll_once()
    assert s.reading() == (0.02, "VALID")                       # mean 200 raw = 2 mV over 0.1 ohm
    assert s.chip.avg_reads == 8 and not bus.seq
