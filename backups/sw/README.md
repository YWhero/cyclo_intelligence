# SW 환경

[복원 가이드](../README.md)에서 `sw`를 선택한다. `/mnt/ssd/sungwoo` 아래의 Cyclo `34d9cc3` 및 AI Worker `0b2fa1e`를 기준으로 로컬 변경을 보존했다. [소스 이력](sources.json) · [모델 목록](models.md) · [전체 파일](manifest.tsv)

| 복원 경로 | 확인할 내용 |
|---|---|
| `cyclo_intelligence/`, `ai_worker/` | Cyclo의 실제 GR00T `822fe7a` 및 표준 런타임 `e81d02b`, UI·정책·로봇·Nav2 소스, Dockerfile과 Compose |
| `container-data/cyclointelligence_sw_container/` | 실제 UI 자산과 포트 설정, `workspace/`의 전체 내비게이션·BT·ViTacFormer 설정·DA-Fusion·트래커 소스 |
| `container-data/aiworker_sw_container/workspace/` | Zenoh 카메라 수정 소스와 진단 도구. 테스트용 개인 키가 내장된 외부 Rust 테스트 파일은 제외 |
| `reference/host-tools/` | TTG와 GuidedVLA 작업 당시의 패치, UI 및 확인 스크립트 |
| `reference/original-build/`, `rebuild/` | 당시 빌드 레시피와 복원된 소스용 ARM64 빌드 레시피 |
| `reference/runtime/` | 이미지 식별 정보와 [실행 설정](files/reference/runtime/cyclointelligence_sw_container/run.json), 패키지 버전, 추가 ROS 소스, Nginx와 s6 설정 |

## 현장 구성 복원 순서

1. `rebuild/`로 이미지를 빌드한다. 현장 Cyclo 이미지의 기준 소스 `4cc28ee`와 마운트한 작업본이 다르다. 재빌드용 Cyclo Dockerfile에 실행 환경에서 확인한 `robotis_interfaces`와 `cyclo_manager` 커밋을 고정했다.
2. `cyclo_intelligence/docker/docker-compose.yml`과 `docker-compose.sw.yml`의 경로를 복원 위치로 맞춘다. `docker/.env`에는 작업공간과 Hugging Face 경로만 담았다. 모델과 캐시는 별도로 준비한다. 현장 마운트는 `run.json`의 `mounts`를 기준으로 대조한다.
3. `reference/runtime/cyclointelligence_sw_container/rootfs/` 아래의 `root/hf-progress-7080/src`와 `root/led-mode-7080/src`를 확인한다. 현장과 같은 위치에 두고 ROS Jazzy와 기본 작업공간을 먼저 로드한 뒤 각각 별도 작업공간에서 `colcon build`한다. 첫 작업공간은 중첩된 `src/cyclo_data/recorder/rosbag_recorder`도 빌드 대상에 포함한다.
4. `root/ros2_ws/install/setup.bash` 끝의 서비스 조건문을 확인한다. `cyclo_intelligence` 서비스에서만 추가 작업공간 두 개를 순서대로 로드한다. 생성된 setup 파일 전체를 다른 환경에 덮어쓰지 않는다.
5. `ui/cyclo-config.js`, Nginx와 실행 설정의 포트를 맞춘다. 이 장비는 UI 7080, rosbridge 7090, 영상 7082·7085, supervisor 7100이었다. `root/ttg-sw-20261217/ui`는 당시 작업 소스이며 서비스 중인 정적 파일은 마운트된 `ui/`에서 가져왔다.
6. 장비를 연결하기 전에 `docker compose -f docker-compose.yml -f docker-compose.sw.yml config -q`로 구성을 확인한다. 로봇 연결 전 카메라 시리얼과 주행 지도를 다시 대조한다.

조사 시점에 `cyclointelligence_sw_container`가 실행 중이었다. SW AI Worker는 보존된 호스트 파일과 이미지 메타데이터를 기준으로 정리했다. 종료된 컨테이너에만 있었던 임시 변경은 확인할 수 없다.
