# 2026 연말발사 · 11월 27일

지상국의 **OPEN LOG**에서 [SD 원본](sd/flight_006.bin)을 열면 센서 데이터와
이벤트를 함께 볼 수 있다. 무선 수신 상태를 살펴볼 때는
[지상국 CSV](log_20261127_140813.csv)와 [이벤트](log_20261127_140813.txt)를 사용한다.

## 기록별 범위

| 출처 | 파일 | 센서 프레임 |
|---|---|---:|
| SD 카드 | [BIN](sd/flight_006.bin) · [CSV](sd/flight_006.csv) · [TXT](sd/flight_006.txt) | 40,661 |
| QSPI 내장 플래시 | [BIN](qspi/qspi_002_readback_20261127.bin) | 15,991 |
| 지상국 수신 | [CSV](log_20261127_140813.csv) · [TXT](log_20261127_140813.txt) | 5,139 |
| 발사 전 대기 | [CSV](prelaunch/log_20261127_135349.csv) · [TXT](prelaunch/log_20261127_135349.txt) | 11,305 |

기록마다 시작 시각과 기록 주기가 다르다. 같은 행 번호를 같은 시각으로
간주하지 않는다. 발사 전 대기 기록은 별도 세션이며 초기값 비교용이다.

[SD 이벤트](sd/flight_006.txt)에서 M7의 미션 시각으로 읽은 상태 전환은
다음과 같다. 각 시각은 펌웨어가 해당 상태를 판정한 시점이다.

| 상태 | 미션 시각 (ms) |
|---|---:|
| PRELAUNCH | 0 |
| LAUNCH | 162,955 |
| DEPLOY | 170,256 |
| LANDED | 224,135 |

## 소스 복원 근거

팀의 설명에 따라 `Avionics-RENEWAL team5 done 20261126.zip`의 기본 모드를
BENCH에서 FLIGHT로 바꿨다. [설정 파일](../../../flight-computer/src/m7/tailfin_config_20261126.h)
외에 제어 동작을 바꾼 부분은 없다. SD에는 `[MODE] FLIGHT`가, QSPI에는
`[TAILFIN] FLIGHT`가 기록돼 있다. 당시 탑재한 바이너리의 해시가 없어
소스 전체가 일치하는지는 확인할 수 없다.

저장소는 기존 진입점 `main_m4.cpp`, `main_m7.cpp`, `Groundstation.py`를
유지한다. ZIP의 해당 파일명에서 날짜를 뺐고 PlatformIO의 경로와 설명을
맞췄다. ZIP에 포함된 BENCH 빌드 캐시와 위성 지도 이미지는 제외했다.

## 원본 대조

`1127 연말발사.zip`에 있던 8개 파일은 이름과 바이트를 보존했다.
[변환기](../../binlog_20261122.py)로 두 BIN을 읽었을 때 건너뛴 바이트는
각각 0이었다. SD에서 다시 만든 CSV와 TXT는 전달받은 파일과 각각 일치했다.
이는 저장된 파일을 읽은 결과이며, 기록 전에 발생한 센서·통신 누락 여부는
별도로 확인해야 한다.

이 폴더에서 `sha256sum -c SHA256SUMS`로 파일 8개를 검증할 수 있다.

| 전달받은 압축 파일 | SHA-256 |
|---|---|
| `Avionics-RENEWAL team5 done 20261126.zip` | `89e0c65b1c3fe2587525eb76604a6c4925e43d61c3b4e4bf959d704ebf94ad1b` |
| `1127 연말발사.zip` | `e30d1c7d7ea58d5062768c246399663665704fa195c451fe0fc447e69d17dca8` |
