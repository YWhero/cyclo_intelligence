# NAM 환경

[복원 가이드](../README.md)에서 `nam`을 선택한다. `/mnt/ssd/nam`의 Cyclo `23e29fc` 및 AI Worker `8d54d50` 작업본을 복원한다. [소스 이력](sources.json) · [모델 목록](models.md) · [전체 파일](manifest.tsv)

| 복원 경로 | 확인할 내용 |
|---|---|
| `cyclo_intelligence/`, `ai_worker/` | NAM 소스, Docker·ROS 설정, GR00T `e81d02b`와 하위 모듈 소스 |
| `ai_worker/ffw_bringup/config/` | Git에서 제외돼 있던 `rs_serial.yaml`, Task 905 ZED 설정, Task 905·943 초기 자세와 산정 근거 |
| `ai_worker-feature-head-led/` | Head LED 별도 작업 트리 `c6afcbe` |
| `container-data/albatross/workspace/` | 카메라 설정 이력, `head-led-dev/src/`의 AI Worker·Cyclo Control·Robotis Interfaces, 패치와 검증·복구 도구 |
| `reference/host-tools/` | Task 905 설정 및 ViTacFormer 별도 작업 파일 |
| `reference/original-build/`, `rebuild/` | NAM 원본 레시피와 현재 소스용 빌드 설정. AI Worker에 적용한 NVIDIA 라이브러리 경로를 포함 |
| `reference/runtime/images/` | NAM 이미지의 이름·ID·기준 리비전 및 주요 실행 설정 |

## 복원 시 구분할 사항

1. 기본 빌드는 `ai_worker/`를 사용한다. `ai_worker-feature-head-led/`와 `head-led-dev/src/ai_worker/`는 서로 다른 시점의 개발본이다. 같은 colcon 작업공간에 세 복사본을 함께 넣으면 패키지 이름이 충돌한다.
2. `albatross/workspace`는 AI Worker의 `/workspace`에 대응한다. `bluejay/workspace`에 있던 모델과 녹화본은 제외했다. 필요한 경우 빈 작업공간을 만들고 [모델 목록](models.md)에서 해당 모델을 준비한다. Compose의 이미지 이름과 볼륨 경로를 복원 위치로 맞추고 장치 연결 전 시리얼과 초기 관절값을 확인한다.
3. 원래 NAM 컨테이너는 조사 당시 실행 중이지 않았다. [dg-aiworker 실행 설정](files/reference/runtime/dg-aiworker/run.json)은 같은 `albatross/workspace`를 마운트한 별도 컨테이너의 기록이다. 이미지 ID는 `520290cebe6c`로 시작한다. 해당 컨테이너의 변경 패키지와 설정은 `reference/runtime/dg-aiworker/rootfs/`로 분리했다. NAM 기본 소스에 자동으로 덮어쓰지 않는다.

종료된 NAM 컨테이너의 임시 파일과 당시 메모리에만 있던 설정은 확인할 수 없다. `dg-aiworker`의 패키지 목록을 원본 NAM의 설치 목록으로 사용하지 않는다.
