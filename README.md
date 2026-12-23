# POSTECH PSI Avionics

POSTECH PSI 로켓의 비행컴퓨터 펌웨어와 지상국 소프트웨어를 함께 관리하는 저장소입니다.
기체에 탑재한 Arduino Portenta H7이 센서 데이터를 읽고 비행 상태를 판단합니다.
지상국은 무선으로 받은 데이터를 실시간으로 표시하고, 비행 후에는 기체에 저장한 원본을 같은 화면에서 재생합니다.

[비행컴퓨터](flight-computer/README.md) · [지상국](ground-station/README.md) · [연말발사 기록](ground-station/logs/2026%20연말발사/README.md) · [NURA 기록](ground-station/logs/2026%20NURA/)

## 시스템 구성

```mermaid
flowchart LR
    S["IMU · 기압계 · GNSS"] --> M7
    subgraph H7["Portenta H7"]
        M7["M7<br/>상태 추정 · 비행 판단"] -->|RPC| M4["M4<br/>기록 · 무선 통신"]
    end
    M7 --> A["꼬리핀 · 낙하산 서보"]
    M4 --> SD["SD 카드<br/>PSILOG v1"]
    M4 --> Q["내장 QSPI 플래시<br/>PSILOG v2"]
    M4 -->|XBee| G["지상국<br/>실시간 표시 · 재생"]
    SD -.->|BIN 파일| G
    Q -.->|BIN 파일| G
```

**M7은 비행 상태를 추정하고 제어합니다.** 100 Hz 주기로 센서를 읽고, IMU의 수직 가속도와 기압고도를 무향 칼만 필터(UKF)로 결합해 고도와 수직속도를 추정합니다.
비행 상태는 `PRELAUNCH → LAUNCH → DEPLOY → LANDED` 순으로 바뀝니다. GNSS 위치는 비행 경로를 기록하고 기체를 찾는 데 사용합니다.

**M4는 기록과 무선 통신을 맡습니다.** M7이 보낸 센서 프레임과 이벤트를 SD 카드에 기록합니다.
내장 QSPI 플래시는 별도 큐를 사용하고 기록 세션도 독립적으로 시작하고 종료합니다.
XBee로는 센서 프레임 네 개 중 하나를 보내므로 기체에서 초당 100개를 기록할 때 지상국은 초당 약 25개를 수신합니다.

**지상국은 같은 비행을 두 가지 방식으로 보여 줍니다.** 비행 중에는 XBee로 받은 자세, 궤적, 고도, 수직속도와 센서 상태를 표시합니다.
비행 후에는 기체의 BIN 파일을 열어 무선 수신이 끊긴 구간까지 살펴볼 수 있습니다. 지도 이미지가 없으면 격자 위에 궤적을 표시합니다.

## 보드 없이 비행 재생하기

저장소 루트에서 Python 가상환경을 활성화한 뒤 다음 명령을 실행합니다.

```bash
python -m pip install -r ground-station/requirements.txt
python ground-station/Groundstation.py
```

1. 시리얼 포트를 연결하지 않은 상태에서 **OPEN LOG**를 누릅니다.
2. [2026년 11월 27일 SD 원본](ground-station/logs/2026%20연말발사/sd/flight_006.bin)인 `ground-station/logs/2026 연말발사/sd/flight_006.bin`을 엽니다.
3. **PLOT CONTROL**에서 고도와 수직속도를 선택합니다. 재생 막대를 옮겨 [이벤트 기록](ground-station/logs/2026%20연말발사/sd/flight_006.txt)의 `LAUNCH`와 `DEPLOY` 전후를 비교합니다.

이 비행에서 M7이 `LAUNCH`를 기록한 시각은 미션 시작 후 162.955초, `DEPLOY`는 170.256초입니다.
두 시각의 차이인 **7.301초**는 펌웨어가 두 상태를 판정한 간격입니다. 실제 낙하산이 펼쳐진 시점은 별도의 관측 자료로 확인해야 합니다.

## 기록 선택하기

| 확인할 내용 | 사용할 기록 | 읽을 때 참고할 점 |
|---|---|---|
| 센서 변화와 상태 전환 | SD 카드 `flight_NNN.bin` | 센서 프레임과 이벤트가 함께 들어 있습니다. |
| SD 기록과 대조할 구간 | 내장 플래시 `qspi_*.bin` | 기록 시작과 종료 시각이 SD와 다를 수 있습니다. |
| 비행 중 지상에서 수신한 내용 | 지상국 `log_*.csv`와 `log_*.txt` | CSV는 수신 프레임, TXT는 이벤트입니다. |

기록을 비교할 때는 공통 이벤트와 미션 시각을 기준으로 맞춥니다.
[연말발사 자료 안내](ground-station/logs/2026%20연말발사/README.md)에 원본 8개의 출처와 체크섬이 있습니다.
[2026 NURA](ground-station/logs/2026%20NURA/)의 지상국 CSV도 같은 앱에서 재생할 수 있습니다.

## 펌웨어 빌드

저장소 루트에서 PlatformIO로 두 코어를 빌드합니다. 아래 명령은 보드에 업로드하지 않습니다.

```bash
python -m pip install platformio
pio run -d flight-computer
```

[기본 빌드 설정](flight-computer/platformio.ini)은 M4에 `portenta_h7_m4_qspi`, M7에 `portenta_h7_m7_estimates`를 사용합니다.
M7은 비행 판단에 쓰는 추정치와 별도로 비교용 UKF, 이차식, GRU의 출력을 이벤트에 기록합니다.
빌드 결과는 `flight-computer/.pio/build/` 아래에서 환경별로 확인할 수 있습니다.

## 코드와 문서

| 작업 | 시작할 곳 |
|---|---|
| 센서 입력, 상태 추정, 비행 상태 전환 | [M7 메인 루프](flight-computer/src/m7/main_m7.cpp) · [추정기 비교](flight-computer/src/m7/estimates/) |
| 기체 기록과 무선 송신 | [M4 메인 루프](flight-computer/src/m4/main_m4.cpp) · [공통 패킷 정의](flight-computer/src/shared/) |
| 실시간 표시, 로그 재생, 오프라인 지도 | [지상국 코드](ground-station/Groundstation.py) · [사용 설명서](ground-station/README.md) |
| BIN 변환과 QSPI 자료 회수 | [BIN 변환기](ground-station/binlog_20261122.py) · [USB 클라이언트](ground-station/qspi_service.py) · [보드 서비스](flight-computer/src/qspi_service/) |
| 초기 단일 코어 버전 확인 | [기존 펌웨어와 전용 빌드 설정](flight-computer/legacy/README.md) |

## 버전과 변경 이력

`main`의 2026년 연말발사 펌웨어는 11월 26일 Team5 소스에서 꼬리핀 기본 모드만 `BENCH`에서 `FLIGHT`로 바꾼 복원본입니다.
SD와 QSPI 기록에서 `FLIGHT`를 확인했습니다. 당시 탑재한 바이너리의 해시가 없어 전체 코드의 일치 여부는 확인할 수 없습니다.
[복원 커밋](https://github.com/postech-psi/Avionics/commit/0b1f09fa8834f1423122e3b39d977252b5803856)에서 해당 시점의 소스와 기록을 함께 볼 수 있습니다.

새 작업은 `main`에서 브랜치를 만들어 진행하고, 변경 내용과 검증 결과를 풀 리퀘스트에 남깁니다.
이전 개발 단계는 [태그 목록](https://github.com/postech-psi/Avionics/tags)에서 찾을 수 있습니다.
