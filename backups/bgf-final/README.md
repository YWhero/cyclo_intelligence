# BGF_Final 구현 검토

[최종 미션](files/navigation/missions/map_1201/BGF_Final/mission.json)과 [전역 트리](files/navigation/missions/map_1201/BGF_Final/global.xml), [지점별 로컬 트리](files/navigation/missions/map_1201/BGF_Final/locals), [정차 위치](files/navigation/maps/map_1201/spots.json)를 함께 보관했다. `map_1201`의 리비전 180 기준이다. [복원 가이드](../README.md)에 따라 `bgf-final`을 선택한다. 이 묶음은 구현을 추적하기 위한 발췌본이다. 컨테이너를 빌드할 때는 [SW](../sw/README.md)를 사용한다.

| 확인할 내용 | 복원 후 위치 |
|---|---|
| 이동 순서와 정차 지점 | `navigation/missions/map_1201/BGF_Final/`, `navigation/maps/map_1201/spots.json` |
| 작업별 트리와 파지 종료 조건 | `locals/waypoint_1/main.xml`의 `ArucoDock`, `LOAD`, `ArmStateGate`에서 시작 |
| 블록 구현 | `cyclo_intelligence/orchestrator/orchestrator/bt/actions/`의 `aruco_dock.py`와 `arm_state_gate.py` |
| 추론과 TTG 전달 | `cyclo_intelligence/cyclo_brain/policy/groot/`, `policy/common/runtime/main_runtime/ttg_telemetry.py`, `cyclo_intelligence/interfaces/` |
| 로봇과 주행 | `cyclo_intelligence/shared/shared/robot_configs/ffw_sh5_rev1_config.yaml`, `ai_worker/ffw_bringup/config/`, `ai_worker/ffw_navigation/config/navigation_mppi.yaml` 및 `maps/map_1201.*` |

[모델 목록](models.md)은 실행 트리의 LOAD, 별도 다운로드 기록, 미연결 편집 노드를 구분한다. `__pending__` 트리에 남은 경로를 실행 모델로 해석하지 않는다. 복원한 `navigation/`은 SW의 `/workspace/navigation`에 대응한다. 지도 원점과 정차 위치, 카메라 시리얼, 실제 장비 모델 및 마운트 경로를 확인한 뒤 사용한다.
