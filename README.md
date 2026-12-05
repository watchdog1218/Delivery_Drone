# Delivery_Drone

MATLAB/Simulink 기반 450 mm급 배달 드론 시뮬레이션 프로젝트입니다. 운항 제어기, 카메라 기반 드롭존 인식, 적재물 분리, 배터리 모델, 센서 노이즈, HIL 인터페이스 구조 및 실시간 3D 시각화를 한 Simulink 모델로 구성합니다.

## 주요 기능

- 탑재용 비행 컨트롤러와 시뮬레이션 전용 비행체를 분리한 구조
- 위치·자세·각속도 캐스케이드 제어
- 속도 모드, 각도 모드, 자율 배달 미션 모드
- 드롭존 마커와 사람 인식 시뮬레이션
- 적재물 장착 및 낙하 시뮬레이션
- 배터리 SOC, 내부 저항, 전압 하강 및 속도 제한 모델
- 실시간 제어 패널과 추적 카메라 3D 뷰
- 일괄 시뮬레이션 및 하드웨어-in-the-loop(HIL) 전환 구조

## 구성 요소

| 파일 | 설명 |
|---|---|
| `DroneDelivery.slx` | 전체 드론 시뮬레이션/제어 모델 |
| `dl_build_model.m` | `DroneDelivery.slx`를 생성하는 모델 빌드 스크립트 |
| `dl_params.m` | 기체, 모터, 배터리, 센서 및 제어기 파라미터 |
| `DLPanel.m` | 시뮬레이션용 조종 패널 UI |
| `DLViz3D.m` | 드론과 적재물, 드롭존을 표시하는 실시간 3D 뷰 |
| `dl_run_mission.m` | 화면 없이 미션을 실행하고 결과를 출력하는 스크립트 |
| `dl_batch_input.m` | 무창 일괄 시뮬레이션 설정 |
| `dl_live_test.m` | 사람이 접근/이탈하는 자율 배달 통합 시험 |
| `dl_hil_mode.m` | 시뮬레이션 모드와 HIL 모드 전환 |
| `mfd_*.m` | 제어기, 플랜트, 센서, 배터리, 카메라 및 명령 생성 MATLAB Function 코드 |
| `FlightController.exe` | 생성된 비행 컨트롤러 실행 파일 |
| `FlightController_grt_rtw.zip` | GRT 기반 비행 컨트롤러 생성 패키지 |
| `generated_FlightController_GRT_HOST_ONLY.zip` | 호스트 전용 생성 패키지 |

## 요구 사항

- MATLAB
- Simulink
- MATLAB System 및 MATLAB Function 블록을 지원하는 환경

모델 빌드 및 실행 시 제공된 `.m` 파일이 MATLAB 작업 경로에 포함되어 있어야 합니다.

## 시작하기

MATLAB 작업 폴더를 저장소 루트로 설정한 뒤 실행합니다.

```matlab
% 파라미터 로드 및 모델 생성
dl_params
dl_build_model
```

생성된 `DroneDelivery.slx`를 열고 실행하면 제어 패널과 3D 뷰가 표시됩니다.

## 무창 배달 미션 실행

```matlab
% 기본 자율 미션 실행
dl_run_mission([], 90)
```

사람이 드롭존에 접근하는 시나리오를 포함해 실행할 수도 있습니다.

```matlab
demo = struct('DemoMode',2, 'DemoRun',1, 'DemoFlight',1, ...
              'DemoPerson',1, 'DemoPersonT0',7, 'DemoPersonT1',22);
dl_run_mission(demo, 60)
```

이 스크립트는 미션 상태 타임라인, 패키지 분리 시점과 위치 오차, 자세 최대값, 모터 속도, 배터리 변화량 및 착륙 오차를 콘솔에 출력합니다.

## 라이브 시험

실시간으로 제어 패널을 조작하는 통합 시험을 실행합니다.

```matlab
dl_live_test
```

시험은 약 34초 동안 실행되며 다음 동작을 스크립트로 수행합니다.

1. 자율 미션 모드, 이륙, 미션 시작
2. 시뮬레이션 시간 7초에 사람이 드롭존 근처에 접근
3. 시뮬레이션 시간 13초에 사람이 이탈

## 제어 모드

### VELOCITY

왼쪽 스틱은 상하 및 좌우 속도, 오른쪽 스틱은 전후 및 회전을 조정하며 위치를 유지합니다.

### ANGLE

왼쪽 스틱으로 고도와 회전, 오른쪽 스틱으로 롤과 피치를 조정합니다.

### AUTO DELIVERY MISSION

미션은 다음 순서로 진행됩니다.

1. 이륙 및 순항 고도 상승
2. 드롭존 대략 위치로 이동
3. 카메라 마커 정렬
4. 드롭존 하강
5. 패키지 분리
6. 순항 고도로 상승
7. 홈 위치 복귀 및 착륙

사람이 드롭존 근처에 있거나 마커 추적이 일정 시간 이상 실패하면 분리하지 않고 재정렬 또는 귀환을 수행합니다.

## 조종 방법

제어 패널의 드래그형 스틱 또는 키보드로 조작할 수 있습니다.

| 키 | 동작 |
|---|---|
| `W` / `S` | 왼쪽 스틱 상/하 |
| `A` / `D` | 왼쪽 스틱 좌/우 |
| `↑` / `↓` | 오른쪽 스틱 전/후 |
| `←` / `→` | 오른쪽 스틱 좌/우 |
| `Space` | 스틱 중앙 복귀 |
| `X` | 패키지 분리 |
| `C` | 추적 카메라 시점 전환 |

## 파라미터 예시

`dl_params.m`의 주요 설정은 다음과 같습니다.

- 프레임 대각선: 450 mm
- 모터 KV: 920
- 배터리: 3S, 11.1 V
- 사용 패키지 질량: 0.40 kg
- 순항 고도: 1.5 m
- 분리 고도: 0.8 m
- 정렬 허용 오차: 0.12 m
- 제어 주기: 5 ms
- 카메라: 90°, 640 × 480

일부 관성, 추력 계수, 모터 시상수 및 센서 계수는 추정값으로 표시되어 있으며 실제 측정값으로 교체할 수 있습니다.

## HIL 모드

시뮬레이션 블록과 HIL 인터페이스는 태그로 구분됩니다.

```matlab
% 시뮬레이션 모드로 복원
dl_hil_mode('sim')

% 시뮬레이션 블록을 비활성화하고 HIL 인터페이스 활성화
dl_hil_mode('hil')
```

현재 HIL 블록은 실제 입출력을 연결하기 위한 자리표시자입니다.

## 생성 파일

다음 아티팩트는 생성된 빌드 또는 배포 산출물로 포함되어 있습니다.

- `FlightController.exe`
- `FlightController_grt_rtw.zip`
- `generated_FlightController_GRT_HOST_ONLY.zip`
- `DroneDelivery.slxc` 캐시 파일

## 라이선스

MIT License. 자세한 내용은 [`LICENSE`](LICENSE)를 참조하십시오.

Copyright (c) 2026 Jeong-hyo Lee
