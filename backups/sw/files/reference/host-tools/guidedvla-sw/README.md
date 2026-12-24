# SH5 GuidedVLA 적용 및 검증 기록

2026-12-14 SW Jetson에서 확인했다. Inference 화면에서 **SH5 Rev1 → GR00T → N1.7 → PyTorch**를 선택한다. Policy Path에 아래 경로를 넣으면 기본값은 검증 점수가 더 낮은 7,000스텝이다.

```text
/workspace/model/groot/RobotisSW/GR00T-N1.7-SH5-1059-1060-ThreeCam-GuidedVLA-20261213
```

10,000스텝은 위 경로 끝에 `/checkpoint-10000`을 직접 입력한다. 두 스텝 모두 상위 폴더에 있는 공통 파일을 사용한다. 로컬 모델 루트에 추가한 `inference_instructions.json`은 두 스텝에서 아래 여섯 명령을 제공한다.

| 오른손 | 왼손 |
|---|---|
| right first tape | left second tape |
| right third tape | left fourth tape |
| right fifth tape | left sixth tape |

## 적용 범위

- [논문](https://arxiv.org/abs/2605.12369)과 [저자 구현](https://github.com/GuidedVLA/GuidedVLA)에서는 객체, 스킬, 기하 정보를 서로 다른 어텐션 헤드에 학습시킨다. [SH5 배포본](https://huggingface.co/RobotisSW/GR00T-N1.7-SH5-1059-1060-ThreeCam-GuidedVLA-20261213/tree/ab629d78baf0e6e4ea9fb66710270e3f0d362439)은 DiT 블록 14, 18, 22, 26의 원래 헤드 0–1, 6–7에 각각 객체와 스킬 감독을 적용했다. 추론 시에도 별도 제어 분기의 헤드 4–5가 DA3 특징을 사용한다. SAM2 마스크와 스킬 라벨은 학습에만 쓰인다.
- 어댑터는 모델 전용 프로세스에서 배포본의 GR00T, GuidedPolicy, DA3와 가중치 복원 코드를 사용한다. 배포본의 Python 파일을 SHA-256으로 대조한 뒤 검증된 파일만 임시 경로로 복사한다. 모델이나 코드가 바뀌면 새 리비전의 호환성을 확인하고 해시 목록을 갱신해야 한다.
- `policy.load_policy`의 초기화 과정은 Jetson에 맞게 변경했다. 기존 Cosmos 캐시(9ce19a195e423419c349abfc86fd07178b230561)에서 구조와 토크나이저를 읽고, 빈 파라미터를 GPU에 할당한 뒤 tied weights와 RoPE를 복구한다. 번들 VLM, DA3와 expert 16개 샤드를 검증하고 복원한다. FP32 파라미터와 BF16 autocast를 사용한다. Python 3.10용 SHA-256 계산을 사용한다.
- 기존 SW RobotClient의 손목 회전 보정, 카메라와 관절 및 촉각 시각 검사, 부위별 키 변환을 재사용한다. 헤드, 왼손목, 오른손목 순으로 RGB를 처리한다. 좌우 팔 7개씩, 손 20개씩, 촉각 45개씩을 입력한다. 촉각은 손별 센서 1~5, 각 Present Pressure 1~9 순서다. 프로세서가 관절과 촉각을 분리하고 촉각은 32차원으로 인코딩한다. 출력은 한 번 역정규화한 절대 목표이며 순서는 arm_left, arm_right, hand_left, hand_right다.
- 일반 DiT TensorRT 경로에는 DA3와 GuidedAttention이 빠지므로 빌드와 로드 양쪽에서 차단한다. 첫 추론이 4초를 넘어서 LOAD 안에서 합성 입력으로 예열한다. 기존 VLM 미리보기와 TTG(프레임 단위)를 유지한다. 미리보기는 VLM의 어텐션이며 DA3 시각화 용도가 아니다.

## 검증 결과

| 항목 | 결과 |
|---|---|
| 로컬 모델 원본 | 고정 리비전 파일 102개 대조 완료 |
| 7,000스텝 | 실센서 3회, 청크당 1.118 / 1.098 / 1.204초 |
| 10,000스텝 | 독립 Cyclo 라우터에서 로드와 예열 약 54초, 실센서 2회 1.091 / 1.123초 |
| 출력 검증 | 5회 모두 유한한 40×54, TTG 수신 |
| 7,000스텝 합성 입력 | 같은 모델 객체, 같은 입력과 시드로 배포본 predict와 비교해 네 관절 그룹 최대 절대 오차 0 |
| 7,000스텝 메모리 | PyTorch CUDA 최대 할당 약 14.35 GiB. 전체 시스템 사용량과 별도 |
| 회귀 테스트 | 호스트 46개와 컨테이너 촉각 4개 통과 |

실센서 시간은 정책 호출과 미리보기를 포함한다. 30 Hz에서 40프레임은 약 1.33초 분량이다. 위 측정으로 연속 제어 주기 충족이나 작업 성공을 보장할 수 없다. 검증에서는 명령 발행을 끈 상태로 센서만 읽었다. UI 조작부터 실기 구동까지의 통합 시험과 테이프 집기 성공률 평가는 수행하지 않았다.

## 배포 파일

SW 소스는 `/mnt/ssd/sungwoo/cyclo_intelligence/cyclo_brain/policy/groot`에 있다. 기존 마운트가 `/app/runtime`과 `/app/groot_engine`에 연결되어 있어 이미지 재빌드 없이 적용했다. 이 마운트와 SW의 기존 촉각 및 정책 라우터 변경이 전제다. 다른 장비의 기본 main에는 그대로 적용하기 어렵다.

`guidedvla-sw.patch`는 적용 전 SW 작업 트리와의 차이이며 로컬에 이미 반영돼 있다. `original/`에 변경 전 파일을 보존했다. 패치에는 모델 폴더의 별도 명령 파일이 포함되지 않아 이 폴더에 사본을 뒀다. `verify_synthetic.py`는 실센서 없이 배포본과 출력 비교를 재현한다. GPU가 비어 있을 때 아래 명령으로 실행한다.

```bash
docker exec -i -e HF_HUB_OFFLINE=1 -e NO_ALBUMENTATIONS_UPDATE=1 \
  -e PYTHONPATH=/app:/policy_runtime:/zenoh_sdk:/robot_client_sdk:/gr00t \
  groot_server python3 -u - < /home/robotis/guidedvla-sw/verify_synthetic.py
```
