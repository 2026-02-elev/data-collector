# cellguard-edge v3.1 (Raspberry Pi): 운영용 엣지 프로그램

Pi Zero 2 W에서 상시 돌아가는 프로그램이다. Nano(펌웨어 `0.2.0-RUNTIME`, `0.1.9-RUNTIME`도 동작)와 UART로 통신하고, 측정값을 MQTT TLS로 서버(`mqtts://mqtt.misakachan.moe:8883`)에 올린다.

1. **AI 판정**: MLOps에서 학습한 모델(residual, classifier, load_esr)로 1초마다 셀 상태를 판정한다. 이상이 확정되면 서버에 보고한다.
2. **모델 OTA**: API 게이트웨이(`/api/v1/ota/...`)의 OTA 대상이 바뀌면 새 모델을 받아 검증한 뒤 교체하고, 결과를 게이트웨이에 보고한다.
3. **모드 전환**: 랜덤 고장 모드(단일·복합 고장)와 데이터 수집 모드를 오간다. 전환은 Pi에서 명령으로 하거나 서버에서 MQTT로 한다.

이 폴더(`edge/`)가 실물 장비에서 쓰는 프로그램이다. 저장소 상위의 `cg_collector/`는 예전 펌웨어(0.1.6/0.2.0)용 감독형 수집기다.

## 모드

| 모드 | 하는 일 |
| --- | --- |
| `collect` | 계통 수집 사이클을 돈다. 충전(600/700/800 mV) → 자극 → 균형 → 방전 순서다. 자극(control, ESR, 누설, 과열)과 셀을 차례로 바꾼다. 예전 `auto` 모드와 같다 |
| `fault` | 랜덤 고장 에피소드를 돈다. 구성은 고장 없음 15 %, 단일 고장 45 %, 복합 고장 40 %다. 에피소드가 끝나면 AI가 무엇을 맞혔는지 채점한다 (`EPISODE_RESULT`) |
| `passive` | 출력을 끄고 측정·전송·AI 판정만 한다 |

AI 판정은 세 모드 모두에서 돈다.

### 랜덤 고장 에피소드 (`fault`)

순서: SELFTEST/SESSION → 기준 측정 30 s → 충전 → 유지 20 s → 고장 주입 → 관찰 45 s → 열 식힘 → 균형 → 방전 → 휴지 30 s

- **복합 고장**은 종류 2개를 고른다(25 % 확률로 3개). 셀은 50 %는 한 셀에 모으고, 50 %는 셀마다 따로 고른다.
- **Nano `0.2.0-RUNTIME` 이상이면 복합 고장을 동시에 넣는다** (`fault_overlap`, 기본 켬).
  - 과열·누설을 함께 켜고, 둘 다 켜진 동안 ESR 부하 펄스를 넣는다.
  - 펄스는 `DISCHARGE 0` + `ESR n 0`으로 끝낸다. OFF는 다른 고장까지 모두 끄기 때문에 쓰지 않는다.
  - 과열·누설은 각자 정해진 시간에 `HEAT n 0` / `LEAK n 0`으로 끈다. 펌웨어도 `heat_s`·`leak_s`로 따로 끊는다.
  - 마지막에 OFF로 전부 끈다.
  - 동시 한도: ESR 2셀, LEAK 2셀, HEAT 1셀. 고장이 켜져 있는 동안 RAMP(충전)는 펌웨어가 거절한다.
  - 하트비트가 5 s 끊기면 전부 꺼진다.
- **`0.1.9-RUNTIME`은 액추에이터를 한 번에 하나만 허용한다.** 그래서 쉬는 시간 없이 연달아 넣어 효과가 겹치게 한다.
  - 과열을 맨 앞에 둔다. 히터를 끈 뒤에도 온도 상승이 수십 초 남아서, 이어지는 누설·ESR과 겹친다.
- `EPISODE_RESULT`의 `overlap`이 true면 동시 주입이다.
- 누설·과열은 펌웨어 한계 시간(`leak_s`, `heat_s`)의 50~100 % 중 무작위로 정한 시점에 끊는다.
- **ESR 주입은 짧은 부하 펄스로 한다.** ESR은 전류가 흐를 때만 전압 강하로 드러나기 때문이다.
  - 펄스 순서: ESR 켜기 → 접점 안정 0.35 s → `DRAIN` 1 s → OFF
  - 펄스 동안 Nano가 부하 측정(CGP)을 보내고, `load_esr` 모델이 이를 판정한다.
  - ESR 없는 기준 펄스(control_load)를 먼저 한 번 넣는다.
  - 1초 펄스는 펌웨어 방전 무반응 검사(4 s)보다 짧다.
- 출력과 안전 한계는 v2와 같다. 판단은 펌웨어가 맡고, Pi는 스프레드 가드와 셀 하한을 지킨다.

## AI 판정과 보고

| 모델 | 입력 | 맡는 고장 (실측 학습 v1) |
| --- | --- | --- |
| `residual` ② | 1초 측정 | 과열 (온도 상승 잔차). 실측 탐지율 100 %, 지연 약 19 s, 시간당 오경보 0 |
| `classifier` ③ | 최근 20 s 창 | 누설, 과열 (이벤트 단위 100 %). ESR 정밀도가 낮아 ESR은 보고하지 않는다 |
| `load_esr` | 부하 측정(CGP)과 직전 휴지 전압 | ESR (부하 재현율 98 %, 셀 식별 100 %, 오경보 0 %) |

**새 모델 (2026-11-23)**: MLOps가 실측 복합 고장 데이터셋(2026-11-18\~20, 772 에피소드)으로 다시 학습했다.
Pi 판정 규칙대로 에피소드를 재생해 비교한 test 결과다 (MLOps `docs/results/2026-11-23_fault_dataset.md`).

| 패키지 | 이 코드 이전 버전에서 | test 결과 (v1 대비) |
| --- | --- | --- |
| `residual-v5`, `load_esr-v2` | 설치됨 (형식 같음) | 내부저항 탐지 81 → 88 %, 오경보 104 → 65건 |
| 위 + `classifier-v3` (멀티레이블) | 이 버전부터 읽음 (이전 버전은 테스트 벡터에서 거절) | 오경보 104 → 12건, 정상 에피소드 오경보 0/27 |

- **멀티레이블 ③** (`classifier_type: multilabel`): ESR·LEAK·HEAT 독립 확률이고, 모델 파일의 `thresholds` 이상이면 그 고장이다.
  - 셀마다 `labels`(고장 목록)를 낸다. 한 셀의 누설+과열도 같이 낸다.
  - `label`은 셀마다 대표 하나다. 기존 단일 레이블 모델은 예전과 같다.

- **판정 확정 규칙**:
  - residual: 경보 3회 연속
  - classifier: 같은 고장이 3창 연속이고 확률 0.6 이상
    - 멀티레이블 모델은 셀·고장마다 따로 센다. 모델 임계값 이상이 3창 연속이면 확정하고, 한 셀에 둘 이상 확정될 수 있다.
  - load_esr: 1회
- **해제 규칙**: 경보 없음이 10회 이어지면 해제한다. 같은 (모델, 셀)은 해제 전까지 다시 보고하지 않는다.
- **추론 부담**: Pi Zero 2 W에서 1초 측정 한 번에 약 26 ms. 수신 스레드와 따로 돈다.
- **정답(ground truth)**: Pi는 자신이 무엇을 주입했는지 알고 있다. CGT·CGP의 액추에이터 마스크(esr, leak, heat)로 셀별 주입 시점을 기록하고, 판정마다 맞혔는지 붙인다. `match` 값은 다음과 같다.
  - `injected`: 주입한 고장을 맞힘
  - `balance`: 균형용 방전 셀을 누설로 본 경우
  - `none`: 근거 없는 판정 (오경보)
  - 인정 시간은 과열 180 s, 누설 60 s, ESR 30 s다.

**서버로 가는 메시지** (모두 `cellguard/v1/{device}/…`, QoS 1, 오프라인이면 outbox에 쌓였다가 보낸다)

| 토픽 | kind / event_type | 내용 |
| --- | --- | --- |
| `diagnostics` | `AI_DETECTION`, `AI_CLEARED` | 모델, 모델 버전, 셀, 고장 종류, 점수, `match`, ground_truth, 모드, 에피소드, `protection` |
| `events` | `ai_prediction_v1` | 모든 판정의 확정(`is_anomaly=true`)과 해제(`false`, `predicted_fault_type="NONE"`). 아래 참고 |
| `events` | `OBSERVABLE` | ESR, LEAK, HEAT 판정. 같은 (종류, 셀)은 120 s에 한 번만 보낸다. `details.source = "edge_ai"` |
| `events` | `TRIPPED` (`details.cause = "AI_PROTECT"`) | ② 이상으로 시험을 멈춤 (아래 "잔차 보호") |
| `diagnostics` | `AI_PROTECT_STOP`, `RAW5HZ_UNSUPPORTED` | 잔차 보호 정지 근거, 펌웨어에 5 Hz 스트림이 없음 |
| `diagnostics` | `EPISODE_START`, `EPISODE_RESULT` | 에피소드 계획, 실제 주입한 고장별 탐지 여부·지연, 오경보 목록 |
| `diagnostics` | `OTA_CHECK`, `OTA_RESULT` | OTA 확인 결과와 적용, 실패, 되돌림 |
| `diagnostics` | `COMMAND_ACK`, `MODE_REQUEST`, `MODE_START` | 원격 명령 처리, 모드 전환 |
| `telemetry` | `normalized_sample_v1` | `scenario_id = edge_collect_v3`, `edge_fault_v3` 또는 `edge_passive_v3`. 에피소드 ID는 `cycle_id`(`…:e00012`)에 담긴다 |

- **`ai_prediction_v1`** (계약 B, `schemas/ai_prediction_v1.schema.json`)
  - `model_name`/`model_version`은 게이트웨이 이름이다: residual → `residual`, classifier → `fault_classifier`, load_esr → `load_classifier`. 버전은 `{게이트웨이 이름}-{MLOps 버전}` (예: `fault_classifier-v3`).
  - `anomaly_score`(0~1): ③은 확률, ②는 `score/(score+임계값)`, load_esr은 `z/(z+임계값)`. 임계값을 넘으면 0.5보다 크다. 원래 점수는 `scores`, `threshold`, `probability`에 같이 넣는다.
  - `predicted_fault_type`: ESR·LEAK·HEAT. ②의 `ANOMALY`는 계약 enum에 없어 `null`로 보내고 `fault_label = "ANOMALY"`를 따로 붙인다.
  - `prediction_id = {run_id}:ai:{stage}:c{cell}:{label}:{event}:{ms}`. `stage`는 `residual`, `classifier`, `load_check`.
  - 끄기: `ai_predictions: false`.
- **telemetry 추가 필드** (계약 C): `model_ver`(설치된 게이트웨이 버전 3개, AI가 꺼져 있으면 null), `record_status`(`OK`, 전압 측정 품질이 나쁘면 `MISSING_TELEMETRY`), `firmware_version`(모르면 `"unknown"`), `hardware_revision`, `pack_current_a`, `current_quality`. `fault_modeled_applied`는 그대로 둔다.
- **fault_event_v1**: 게이트웨이 스키마가 기준이다 (`device_id`, `occurred_at`, `event_type`, `fault_type` 필수, `fault_type`은 enum 밖이면 `NONE`). `cg_collector/events.py`도 `device_id`·`occurred_at`을 쓴다. `schemas/fault_event_v1.schema.json`은 게이트웨이 필수 항목 + 수집기 필드(선택)로 맞췄다.

## 모델 OTA (API 게이트웨이, 계약 A)

Pi는 MLOps에 직접 묻지 않는다. 모두 `gateway_url`(기본 `https://cellguard.misakachan.moe/api/v1`)을 거친다.

- **확인 주기**: 시작 30 s 뒤, 그다음 1시간마다(`ota_interval_s`). `ota` 명령이나 MQTT로 바로 확인시킬 수도 있다.
- **경로**:
  1. `GET /ota/targets/{게이트웨이 이름}?current_version={지금 버전}`: 처음엔 설치된 모델이 없어 `{이름}-none`으로 묻는다 (게이트웨이는 `current_version`이 없으면 400). 404면 대상 없음(지금 모델 유지), `update_available=false`면 최신.
  2. `GET target_model.download_url` (`/api/v1/ota/models/{버전}/download`, 게이트웨이 origin 기준으로 붙인다)
  3. `POST /ota/deployments` (`ota_deployment_v1`): `status`는 `success`, `failed`, `rolled_back`. `deployment_id = {device}:{이름}:{버전}:{status}:{ms}`.
     - 201 기록, 200 중복, 400 거절(대개 게이트웨이에 등록 안 된 버전): 설치 결과는 바뀌지 않고 diag `OTA_RESULT`에만 남는다.
  4. `GET /packs/{pack_id}/calibration`: 있으면 residual이 그 값으로 로드되는지 확인한 뒤 `calibration.json`을 바꾼다. 404면 지금 파일을 유지한다.
- **인증**: `Authorization: Bearer {EDGE_TOKEN}`. 게이트웨이와 같은 origin으로 가는 요청에만 붙인다 (다른 호스트로 가는 다운로드에는 안 붙임). 토큰은 `secrets.env`의 `EDGE_TOKEN=`에서 읽고 로그에 내지 않는다.
- **설치 전 검증**:
  1. 다운로드 응답의 `X-Model-Name`·`X-Model-Version`이 대상과 같고, 크기가 `size_bytes`, SHA-256이 `sha256_hex`(`X-Model-SHA256`)와 같은지
  2. manifest의 파일별 체크섬 (manifest `name`은 MLOps 이름 또는 게이트웨이 이름)
  3. `test_vectors.json`: 서버가 만든 입력과 기대 출력을 Pi 코드로 다시 계산해 같은 값인지 본다 (학습-서빙 불일치 방지)
- **설치**: `models/<name>/current`로 바꾸고, 직전 버전은 `previous`에 남긴다. 게이트웨이 버전은 `current/gateway.json`에 적는다. 새 모델이 실제 설정으로 로드되지 않으면 되돌리고 `rolled_back`으로 보고한다.
- **보고**: 게이트웨이 `POST /ota/deployments`와 MQTT diag `OTA_RESULT`(응답 코드·메모 포함). `status`의 `ota`에 게이트웨이 버전, 마지막 결과, calibration 상태가 보인다.
- **서버 없이 설치**: `cellguard-edge ota-install residual residual-v1.zip`. 같은 검증을 거친다. 설치하면 서비스가 바로 다시 읽는다.
  - 새 모델: `ota-install residual residual-v5.zip`, `ota-install load_esr load_esr-v2.zip`, `ota-install classifier classifier-v3.zip`
  - 서버 없이 설치한 모델은 게이트웨이에 배포 보고를 하지 않는다 (게이트웨이 버전은 `{이름}-{manifest 버전}`으로 둔다).

## 잔차 보호 (계약 E)

② residual 이상이 확정되면 실험을 소프트 정지한다. ③ 분류기가 "정상"이라 해도 취소하지 않는다.

- **정지**: 다음 tick에 출력 OFF → diag `AI_PROTECT_STOP`(모델, 셀, 점수, 임계값, 멈춘 모드·단계) → `fault_event_v1` `TRIPPED`(`details.cause = "AI_PROTECT"`, `action = "OFF"`, `latched = false`) → `ai_protect_pause_s`(300 s) 일시정지. 끝나면 하던 모드로 돌아간다. `resume`으로 바로 풀 수 있다.
- **정지하지 않는 경우** (diag `AI_DETECTION`의 `protection`에 이유가 남는다):
  - `disabled`: `ai_residual_protect: false`
  - `recorded_only`: passive, 시작 중, 트립 복구 중, 또는 시연 모드(시연은 기존 `AI_CUTOFF` → `HOST_TRIP` 경로를 그대로 쓴다)
  - `ignored_balance`: Pi가 균형용으로 방전하던 셀 (`ai_protect_ignore_balance: true`)
- `ai_prediction_v1`의 `protection_requested`가 정지(또는 시연 차단)를 요청했는지 알려 준다.

## 팩 전류 (INA219, 계약 D)

`cg_current.py`가 I²C(`ina219_bus` 1, 주소 `0x40`)로 10 Hz 측정하고, CGT 1초 샘플에 가장 최근 값을 붙인다.

- **칩 설정**: CONFIG `0x099F` (bus 16 V, shunt ±80 mV, shunt 12-bit 단일 변환, 연속), CALIBRATION `0x2000`. 칩 안 평균(SADC=1xxx)은 이 보드에서 값이 깨져서(2026-12-02 확인) 쓰지 않고, 폴링마다 shunt를 `ina219_avg_reads`(8)번 읽어 소프트웨어로 평균한다. 10초마다 CONFIG를 확인해 칩이 리셋됐으면 다시 쓴다.
- **값**: `I = shunt_raw × 10 µV / ina219_shunt_ohm × ina219_sign`. 0.1 Ω에서 ±0.8 A까지. 끝(|raw| ≥ 7990)이나 bus OVF면 `OUT_OF_RANGE`(값 null).
- **부호**: + = 팩 충전. 충전 경로에서 VIN+ = H4_1.2로 가정한다. **하드웨어에서 RAMP 충전 중 `status`의 `current_a`가 양수인지 확인**하고, 음수면 config에 `"ina219_sign": -1`.
- **품질**: `VALID`, `MISSING`(0.5 s보다 오래됨), `I2C_ERROR`(연속 5번이면 버스를 닫고 다시 엶), `OUT_OF_RANGE`, `INA219_UNAVAILABLE`(꺼짐·smbus2 없음·칩 없음, 10초마다 다시 시도). 전류가 없어도 수집은 계속한다.
- `VALID`일 때만 AI 입력의 전류(`i`)로 쓴다.
- 필요 패키지: `python3-smbus2`, I²C 켜기(`raspi-config nonint do_i2c 0`), pi가 `i2c` 그룹.

## MQTT TLS

- `mqtt_tls_min` 기본 `"1.3"`. `"1.2"`가 대체값이자 최저값이다. 그보다 낮거나 모르는 값, TLS 1.3이 없는 OpenSSL이면 1.2로 쓰고 `status`의 `mqtt.tls_note`에 남긴다.
- 연결 중 협상 실패로 자동으로 낮추지는 않는다 (다운그레이드 공격 방지). 브로커가 1.3을 못 하면 config에 `"mqtt_tls_min": "1.2"`.
- 2026-12-01 확인: `mqtt.misakachan.moe:8883`은 TLS 1.3으로 협상한다.

## 5 Hz 원본 저장 (ADR-007)

ADR-007은 5 Hz 원본을 Pi에 남기라고 한다. Runtime 0.2.0은 5 Hz로 측정하지만 CGT는 1 Hz로만 보내므로 **펌웨어 변경이 필요하다** (이 저장소에서는 펌웨어를 바꾸지 않았다). Pi 쪽은 준비돼 있고 `raw5hz_enabled: false`(기본)로 꺼 둔다.

**필요한 펌웨어 변경 (제안)**

- 명령 `CGC,seq,STREAM,1` / `CGC,seq,STREAM,0`: CGM 스트림 켜기·끄기. 응답은 다른 명령처럼 ACK. `SYNC`·리셋·트립이면 0으로 돌아간다.
- 프레임 (켜져 있는 동안 측정마다, 5 Hz), 기존 프레임과 같은 `$…*CRC16` 형식:
  ```
  CGM,seq,millis,v1,v2,v3,v4,t1,t2,t3,t4,vq,tq,charge,discharge
  ```
  전압 mV, 온도 0.01 °C, 무효값 `-32768`, 15필드. 한 줄 약 80 바이트 × 5 Hz ≈ 400 B/s라 115200 bps UART에 여유가 있다. `CGF`는 CAPS가 이미 쓰므로 `CGM`을 쓴다.
- CGT(1 Hz), CGP, CGE는 그대로 둔다.

**Pi 동작** (`raw5hz_enabled: true`일 때)

- 수집 사이클 동안 `STREAM 1`, 끝나면 `STREAM 0`. 펌웨어가 `UNKNOWN_CMD`로 답하면 diag `RAW5HZ_UNSUPPORTED`를 한 번 보내고 더 묻지 않는다. 사이클은 그대로 돈다.
- `data/raw5hz.sqlite3`: `raw5hz`(프레임 그대로 + Pi 시각), `raw5hz_1s`(1초 버킷의 셀별 평균·최소·최대, 무효값 제외).
- 보관: `raw5hz_keep_days`(7일), `raw5hz_max_rows`(200만 행). 서버로는 보내지 않는다.

## 설치 / 갱신 (Pi의 pi 계정, sudo 불필요)

```
scp cellguard_edge.py cg_ai.py cg_current.py cellguard-edge.service install.sh cellguard:~/edge-src/
scp tests/fixtures/*-v1.zip cellguard:~/edge-src/models/      # (선택) 서버 없이 v1 모델 설치
scp tests/fixtures/residual-v5.zip tests/fixtures/load_esr-v2.zip tests/fixtures/classifier-v3.zip cellguard:~/edge-src/models/   # (선택) 새 모델
ssh cellguard 'sh ~/edge-src/install.sh'
```

- **필요 패키지**: `python3-paho-mqtt`, `python3-numpy`, `python3-smbus2` (Raspberry Pi OS 기본 저장소). numpy가 없으면 AI만, smbus2가 없으면 전류만 꺼지고 수집은 계속한다.
- **서비스**: systemd **user** 유닛 `cellguard-edge.service`
  - linger=yes라 부팅하면 자동으로 시작한다.
  - 죽으면 10초 뒤 재시작하고, watchdog은 120초다.
- **`~/cellguard-edge/secrets.env`** (600): `MQTT_USERNAME=`, `MQTT_PASSWORD=`, `EDGE_TOKEN=`(게이트웨이 OTA용 Bearer 토큰). 레포에 넣지 않는다.
- **3.1.0 새 설정 키와 기본값**: `gateway_url` `https://cellguard.misakachan.moe/api/v1`(`mlops_url`은 없어짐), `mqtt_tls_min` `"1.3"`, `ai_predictions` true, `ai_residual_protect` true, `ai_protect_pause_s` 300, `ai_protect_ignore_balance` true, `ina219_enabled` true, `ina219_bus` 1, `ina219_address` `0x40`, `ina219_shunt_ohm` 0.1, `ina219_sign` 1, `ina219_period_s` 0.1, `ina219_max_age_s` 0.5, `raw5hz_enabled` false, `raw5hz_keep_days` 7, `raw5hz_max_rows` 2000000.
- **설정 변경**: `~/cellguard-edge/config.json`에 바꿀 키만 적는다. 기본값은 코드의 `DEFAULT_CONFIG`에 있다. 예:
  ```json
  {"fault_weights": {"none": 0.1, "single": 0.4, "compound": 0.5}, "ota_interval_s": 1800}
  ```

## 사용

```
cellguard-edge mode fault        # 랜덤 고장 모드
cellguard-edge mode collect      # 데이터 수집 모드
cellguard-edge pause             # 출력 OFF, 측정·AI만 (지금 모드 기억)
cellguard-edge resume            # pause 전 모드로 (자동 일시정지도 즉시 해제)
cellguard-edge ota               # 게이트웨이 OTA 대상 지금 확인
cellguard-edge ota-install NAME FILE.zip
cellguard-edge status            # 상태 (모드, 에피소드, AI 모델 버전·최근 판정, OTA 결과, MQTT)
journalctl _SYSTEMD_USER_UNIT=cellguard-edge.service -f    # 로그 (journalctl --user 는 비어 보임)
```

ssh로 명령 하나만 실행할 때는 `~/.local/bin`이 PATH에 없으므로 `python3 ~/cellguard-edge/cellguard_edge.py mode fault`처럼 쓴다.

모드를 바꾸면 진행 중인 사이클이나 에피소드를 출력 OFF로 끊고, 새 모드를 바로 시작한다. 모드는 `data/control.json`에 남아 재부팅 뒤에도 유지된다.

**서버에서 원격 명령**: `cellguard/v1/cellguard-pi-01/command`에 JSON을 보낸다. 처리 결과는 diag `COMMAND_ACK`로 돌아온다.

```
{"command": "mode", "mode": "fault"}      # collect | fault | passive
{"command": "pause"}  {"command": "resume"}
{"command": "ota_check"}
{"command": "status"}
```

## 시험

```
python -m pytest edge/tests -q
```

| 파일 | 다루는 것 |
| --- | --- |
| `test_ai.py` | OTA 패키지 검증, 설치, 되돌리기, 테스트 벡터 불일치 거부, 판정 로직(과열 셀만 탐지, load_esr, 분류기 확정·해제), 새 패키지 테스트 벡터, 멀티레이블 ③(셀별 고장 목록, 잘못된 설정 거부, 셀·고장별 확정·해제) |
| `test_edge.py` | 모드 전환, 랜덤 고장 계획(복합·과열 먼저), 펌웨어 버전 판별, 동시 복합 고장 명령 순서(펄스는 OFF 없이, 고장별 정지), 판정과 정답 매칭·중복 억제, 균형 방전 구분, 에피소드 채점, CGT/CGP → AI 입력, 원격 명령 |
| `test_ai.py` (게이트웨이 OTA) | 대상 조회·다운로드·설치·최신, 대상 없음, SHA 불일치, 되돌림 보고, 게이트웨이 400, Bearer는 게이트웨이 origin에만, calibration |
| `test_spec_alignment.py` | `ai_prediction_v1`(세 모델 확정·해제), 해제 이벤트의 종류·점수, telemetry 새 필드와 복합 고장, fault_event_v1(엣지·수집기), 잔차 보호(정지·예외), INA219(설정·부호·범위·오류·재설정), 5 Hz 저장, TLS 최소 버전 |

보내는 메시지는 `schemas/*.json`으로 검사한다 (`tests/schema_check.py`: jsonschema가 있으면 쓰고, 없으면 작은 검사기).

`tests/fixtures/*-v1.zip`은 MLOps가 실측 15세션(2026-11-07~10)으로 학습해 만든 실제 OTA 패키지다.
`residual-v5.zip`, `load_esr-v2.zip`, `classifier-v3.zip`은 실측 복합 고장 데이터셋으로 학습한 MLOps 서버의 패키지다 (② v5·부하 판정 v2는 MLOps 운영 버전, ③ v3는 엣지가 읽을 수 있게 되면 승격).

## 데이터 (Pi)

| 위치 | 내용 |
| --- | --- |
| `data/raw/uart-YYYYMMDD.log` | UART 원본 송수신 전부. 지난 날짜는 gzip으로 묶고 30일 보관한다 |
| `data/outbox.sqlite3` | 서버 PUBACK을 아직 못 받은 메시지. 최대 100만 건 |
| `data/status.json` | 상태 스냅샷. 2초마다 갱신한다 |
| `data/control.json` | 모드, OTA 요청, 모델 다시 읽기 요청 |
| `data/state.json` | 사이클·에피소드 번호 |
| `models/<name>/{current,previous}` | 설치된 모델 (`current/gateway.json`: 게이트웨이 버전) |
| `data/raw5hz.sqlite3` | ADR-007 5 Hz 원본과 1초 집계 (`raw5hz_enabled`일 때) |

## 트립과 일시정지 (v2와 같음)

- **펌웨어 트립**: 출력 OFF → 30초 대기 → RESET → 다음 사이클을 SELFTEST/SESSION부터 다시 시작한다. 진행 중이던 에피소드는 `aborted`로 채점한다.
- **트립 반복**: 1시간 안에 트립이 3번 나면 1시간 동안 실험을 멈춘다 (`TRIP_PAUSE`).
- **충전 무반응** (`CHARGE_NO_RESPONSE`)이 2번 연속 나면 충전 경로가 끊긴 것으로 보고 30분 멈춘다.
  - 다시 실패하면 1시간, 2시간, 최대 4시간으로 늘린다.
  - 충전 경로를 확인한 뒤 `resume`하면 바로 다시 시도한다.
  - 충전 경로: 12 V → MP1584 → `+5V_Cell` → Q3 → R17 → H4(INA219 션트) → RLY2 → FH1 → 스택 최상단
