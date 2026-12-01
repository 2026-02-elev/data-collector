"""CellGuard 팩 전류: INA219 (I²C) 백그라운드 측정 (계약 D).

표준 라이브러리 + smbus2만 쓴다 (Pi OS의 python3-smbus2). smbus2가 없거나 버스를 못 열면
전류만 INA219_UNAVAILABLE로 내고 서비스는 그대로 돈다. I²C 오류가 서비스를 멈추게 하는 일은 없다.

측정
    별도 스레드가 ina219_period_s(0.1 s, 10 Hz)마다 shunt/bus 레지스터를 읽는다.
    CGT 1초 샘플은 가장 최근 측정을 붙인다. 측정이 ina219_max_age_s(0.5 s)보다 오래됐으면
    pack_current_a=null, current_quality=MISSING.

칩 설정 (0x00 CONFIG = 0x099F)
    BRNG=0   bus 16 V 범위 (팩은 4셀 × ~1 V)
    PG=01    shunt ±80 mV (/2)  →  0.1 Ω에서 ±0.8 A.  RAMP 충전·DRAIN 방전은 0.3~0.5 A 정도
    BADC=0011 bus 12-bit (532 µs)
    SADC=0011 shunt 12-bit 단일 변환 (532 µs). 칩 안 평균(SADC=1xxx)은 쓰지 않는다:
             실제 보드의 칩은 평균 모드에서 shunt 값이 깨진다 (2026-12-02 확인, 무부하에서
             0x..FF/0x..00 꼴 쓰레기값 20~250 mV. 12-bit 단일 변환은 모든 PG에서 ±20 µV).
             대신 폴링마다 shunt를 ina219_avg_reads(8)번 ~0.7 ms 간격으로 읽어 소프트웨어로 평균한다.
    MODE=111 shunt+bus 연속 변환
    CALIBRATION (0x05) = trunc(0.04096 / (Current_LSB × R_shunt)), Current_LSB = 5 µV / R_shunt
        → 항상 8192 (0x2000). 0.1 Ω이면 Current_LSB 50 µA, Power_LSB 1 mW.
    전류 값은 shunt 전압 레지스터(부호 있는 16-bit, LSB 10 µV)에서 직접 계산한다
        I = raw × 10 µV / R_shunt × sign   (CURRENT 레지스터는 상태 표시용 교차 확인)
    칩이 리셋되면 (전원 흔들림) CONFIG 값이 바뀐다: 10초마다 확인하고 다르면 다시 쓴다.

부호 (normalized_sample_v1, cg_collector/current.py와 같음): + = 팩 충전, − = 팩 방전.
    충전 경로 +5V_Cell → Q3 → R17 → H4_1.2 ─[shunt]─ H4_1.1 → RLY2 → FH1 → 팩+ 에서 VIN+ = H4_1.2로 가정한다.
    배선이 반대면 ina219_sign = -1 (하드웨어에서 RAMP 충전 중 양수인지 확인할 것).

품질 (normalized_sample_v1 current_quality)
    VALID               최근 측정, 범위 안
    INA219_UNAVAILABLE  꺼짐(ina219_enabled=false), smbus2 없음, 버스·칩을 못 엶 (10초마다 다시 시도)
    I2C_ERROR           읽기 실패 (연속 5번이면 버스를 닫고 다시 연다)
    OUT_OF_RANGE        shunt가 ±80 mV 끝 (|raw| ≥ 7990) 또는 bus OVF. 값은 null
    MISSING             아직 측정 없음 또는 0.5 s보다 오래됨
"""
from __future__ import annotations

import threading
import time

REG_CONFIG, REG_SHUNT, REG_BUS, REG_POWER, REG_CURRENT, REG_CAL = 0, 1, 2, 3, 4, 5
CONFIG = 0x099F
AVG_READS = 8
AVG_GAP_S = 0.0007
CALIBRATION = 8192
SHUNT_LSB_V = 10e-6
SHUNT_FULL_SCALE_RAW = 8000          # ±80 mV with PG=/2
SHUNT_LIMIT_RAW = 7990
OPEN_RETRY_S = 10.0
CONFIG_CHECK_S = 10.0
REOPEN_AFTER_ERRORS = 5


def _s16(msb: int, lsb: int) -> int:
    v = (msb << 8) | lsb
    return v - 0x10000 if v & 0x8000 else v


def parse_address(x) -> int:
    return int(x, 0) if isinstance(x, str) else int(x)


class Ina219:
    """INA219 레지스터 읽기/쓰기. smbus_factory(bus_no) → SMBus 같은 객체 (시험에서 가짜로 바꾼다)."""

    def __init__(self, bus: int, address: int, shunt_ohm: float, smbus_factory=None, avg_reads: int = AVG_READS,
                 sleep=time.sleep):
        self.bus_no, self.address, self.shunt_ohm = int(bus), int(address), float(shunt_ohm)
        self.avg_reads = max(1, int(avg_reads))
        self.sleep = sleep
        if self.shunt_ohm <= 0:
            raise ValueError("ina219_shunt_ohm must be > 0")
        self.factory = smbus_factory
        self.bus = None
        self.current_lsb_a = 5e-6 / self.shunt_ohm

    def open(self) -> None:
        factory = self.factory
        if factory is None:
            from smbus2 import SMBus           # ImportError -> INA219_UNAVAILABLE
            factory = SMBus
        self.bus = factory(self.bus_no)
        try:
            self.configure()
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        bus, self.bus = self.bus, None
        if bus is not None:
            try:
                bus.close()
            except Exception:
                pass

    def _read(self, reg: int) -> tuple[int, int]:
        msb, lsb = self.bus.read_i2c_block_data(self.address, reg, 2)[:2]
        return msb, lsb

    def _write(self, reg: int, value: int) -> None:
        self.bus.write_i2c_block_data(self.address, reg, [(value >> 8) & 0xFF, value & 0xFF])

    def configure(self) -> None:
        self._write(REG_CONFIG, CONFIG)
        self._write(REG_CAL, CALIBRATION)

    def config_ok(self) -> bool:
        msb, lsb = self._read(REG_CONFIG)
        return ((msb << 8) | lsb) == CONFIG

    def read(self) -> dict:
        raws = []
        for k in range(self.avg_reads):
            if k:
                self.sleep(AVG_GAP_S)
            raws.append(_s16(*self._read(REG_SHUNT)))
        raw = max(raws, key=abs)               # 범위 끝 판정은 가장 큰 값으로
        mean = sum(raws) / len(raws)
        bmsb, blsb = self._read(REG_BUS)
        bus = (bmsb << 8) | blsb
        return {"raw_shunt": raw, "shunt_mv": round(mean * SHUNT_LSB_V * 1000, 3),
                "current_a": mean * SHUNT_LSB_V / self.shunt_ohm,
                "bus_v": round((bus >> 3) * 0.004, 3), "ovf": bool(bus & 1)}


class CurrentSampler(threading.Thread):
    """10 Hz 측정 스레드. reading()은 어느 스레드에서나 부를 수 있다 (UART 수신 스레드가 부른다)."""

    def __init__(self, cfg: dict, smbus_factory=None, clock=time.monotonic):
        super().__init__(daemon=True, name="ina219")
        self.enabled = bool(cfg.get("ina219_enabled", True))
        self.sign = -1.0 if float(cfg.get("ina219_sign", 1)) < 0 else 1.0
        self.period = max(0.02, float(cfg.get("ina219_period_s", 0.1)))
        self.max_age = float(cfg.get("ina219_max_age_s", 0.5))
        self.clock = clock
        self.lock = threading.Lock()
        self.chip = None
        self.setup_error = None
        try:
            self.chip = Ina219(cfg.get("ina219_bus", 1), parse_address(cfg.get("ina219_address", 0x40)),
                               cfg.get("ina219_shunt_ohm", 0.1), smbus_factory,
                               avg_reads=cfg.get("ina219_avg_reads", AVG_READS))
        except (TypeError, ValueError) as e:
            self.setup_error = f"bad ina219 config: {e}"
        self.state = "disabled" if not self.enabled else "init"
        self.latest = None                 # (monotonic, current_a | None, quality, details)
        self.next_open = 0.0
        self.next_config_check = 0.0
        self.errors_in_row = 0
        self.counters = {"reads": 0, "errors": 0, "opens": 0, "open_failures": 0, "reconfigured": 0,
                         "out_of_range": 0}
        self.last_error = self.setup_error

    # -- worker
    def run(self) -> None:
        if not self.enabled or self.chip is None:
            return
        while True:
            t0 = self.clock()
            try:
                self.poll_once()
            except Exception as e:             # never let the sampler die
                self.last_error = f"poll: {e!r}"[:200]
            time.sleep(max(0.0, self.period - (self.clock() - t0)))

    def poll_once(self) -> None:
        now = self.clock()
        chip = self.chip
        if not self.enabled or chip is None:
            return
        if chip.bus is None:
            if now < self.next_open:
                return
            try:
                chip.open()
                self.counters["opens"] += 1
                self.state = "ok"
                self.errors_in_row = 0
                self.next_config_check = now + CONFIG_CHECK_S
            except ImportError as e:
                self._unavailable(now, f"smbus2 not installed: {e}")
                return
            except Exception as e:             # no /dev/i2c-N, no chip at the address, permission
                self._unavailable(now, f"open bus {chip.bus_no} addr 0x{chip.address:02X}: {e!r}")
                return
        try:
            if now >= self.next_config_check:
                self.next_config_check = now + CONFIG_CHECK_S
                if not chip.config_ok():       # the chip reset (power dip): write config + calibration again
                    chip.configure()
                    self.counters["reconfigured"] += 1
            r = chip.read()
        except Exception as e:
            self.counters["errors"] += 1
            self.errors_in_row += 1
            self.last_error = f"read: {e!r}"[:200]
            self.state = "error"
            with self.lock:
                self.latest = (now, None, "I2C_ERROR", {})
            if self.errors_in_row >= REOPEN_AFTER_ERRORS:
                chip.close()
                self.next_open = now + 1.0
            return
        self.counters["reads"] += 1
        self.errors_in_row = 0
        self.state = "ok"
        if abs(r["raw_shunt"]) >= SHUNT_LIMIT_RAW or r["ovf"]:
            self.counters["out_of_range"] += 1
            value, quality = None, "OUT_OF_RANGE"
        else:
            value, quality = round(self.sign * r["current_a"], 4), "VALID"
        with self.lock:
            self.latest = (now, value, quality, r)

    def _unavailable(self, now: float, why: str) -> None:
        self.counters["open_failures"] += 1
        self.state = "unavailable"
        self.last_error = why[:200]
        self.next_open = now + OPEN_RETRY_S
        with self.lock:
            self.latest = None

    # -- consumers
    def reading(self, now: float | None = None) -> tuple:
        """(pack_current_a | None, current_quality)."""
        if not self.enabled or self.chip is None or self.state == "unavailable":
            return None, "INA219_UNAVAILABLE"
        now = self.clock() if now is None else now
        with self.lock:
            latest = self.latest
        if latest is None or now - latest[0] > self.max_age:
            return None, "MISSING"
        return latest[1], latest[2]

    def status(self) -> dict:
        value, quality = self.reading()
        with self.lock:
            latest = self.latest
        chip = self.chip
        return {"enabled": self.enabled, "state": self.state, "current_a": value, "quality": quality,
                "age_s": None if latest is None else round(self.clock() - latest[0], 2),
                "bus_v": None if latest is None else latest[3].get("bus_v"),
                "shunt_mv": None if latest is None else latest[3].get("shunt_mv"),
                "bus": None if chip is None else chip.bus_no,
                "address": None if chip is None else f"0x{chip.address:02X}",
                "shunt_ohm": None if chip is None else chip.shunt_ohm, "sign": int(self.sign),
                "config": f"0x{CONFIG:04X}", "calibration": CALIBRATION,
                "range_a": None if chip is None else round(SHUNT_FULL_SCALE_RAW * SHUNT_LSB_V / chip.shunt_ohm, 3),
                "counters": dict(self.counters), "last_error": self.last_error}
