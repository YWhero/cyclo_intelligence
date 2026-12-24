# 1109 장비 소스 및 환경 복원

2026년 12월 24일에 확인한 내부 검토용 기록이다. **미션을 검토할 때는 BGF_Final을, 장비 환경을 다시 구성할 때는 SW 또는 NAM을 선택한다.** 세 묶음은 각각 독립된 디렉터리로 복원된다.

| 선택 | 복원 범위 | 모델 목록 |
|---|---|---|
| [`bgf-final`](bgf-final/README.md) | BGF_Final r180, map_1201, SH5 설정, 파지·도킹·주행·TTG 관련 소스 | [모델과 용도](bgf-final/models.md) |
| [`sw`](sw/README.md) | SW Cyclo 및 AI Worker 소스, 다른 미션과 작업공간, 실행 중인 Cyclo 서비스의 추가 설정 | [이름과 주소](sw/models.md) |
| [`nam`](nam/README.md) | NAM Cyclo 및 AI Worker 소스, 카메라·초기 자세와 Head LED 작업, 공유 작업공간의 별도 실행 기록 | [이름과 주소](nam/models.md) |

## 검증과 복원

저장소 최상위에서 Python 3.10 이상으로 실행한다. 경로 인자를 생략하면 해시만 확인한다. 출력 경로는 새 폴더여야 한다. 복원 과정에서 네트워크, Docker, ROS 및 실기에는 접근하지 않는다.

```bash
python3 backups/restore.py sw
python3 backups/restore.py bgf-final "$HOME/1109-review/bgf-final"
python3 backups/restore.py sw "$HOME/1109-review/sw"
python3 backups/restore.py nam "$HOME/1109-review/nam"
```

한 묶음만 전달하려면 복원된 폴더에 해당 묶음의 `README.md`, `models.md`, `sources.json`을 함께 전달한다. 재빌드 도구와 재검증 기능까지 사용하려면 이 브랜치 전체를 유지한다. 하위 모듈을 초기화하지 않은 상태에서도 복원할 수 있다.

- `manifest.tsv`에서 복원 경로 `path`와 실제 보관 위치 `source`, SHA-256 및 원본 권한을 대조한다. 저장소 루트의 기존 Cyclo 파일과 공통 기구 형상·UI 자산을 재사용한다. 각 `files/` 폴더만 복사하면 누락이 생긴다.
- `sources.json`의 `head`는 현장에서 확인한 기준 커밋이다. 상위 저장소의 `gitlinks`와 실제 하위 모듈 버전이 다르면 하위 경로의 `head`를 따른다. 로컬 수정과 미추적 파일은 복원본에 반영했다. `reference_only`는 시뮬레이터의 출처와 버전만 보존한 항목이다.
- `links.json`에 기록된 내부 심볼릭 링크는 복원 시 다시 연결된다. Git 이력, 소유자, ACL, 실행 중인 프로세스와 장치 상태는 복원 범위에서 제외했다.
- 원본의 Dockerfile·Compose 파일과 과거 빌드 기록, 현재 소스용 재빌드 설정을 분리했다. `reference/`는 확인용이며 실행 환경에 자동 적용되지 않는다.

## 이미지가 필요할 때

ARM64 장비에서 필요한 항목만 선택한다. 아래 예시는 SW용이며 NAM은 첫 번째 인자와 복원 경로를 함께 `nam`으로 바꾼다. 빌드에는 외부 베이스 이미지, 패키지 저장소와 소스 접근 권한이 필요하다.

```bash
bash backups/build.sh sw "$HOME/1109-review/sw" ai_worker
bash backups/build.sh sw "$HOME/1109-review/sw" cyclo_intelligence
bash backups/build.sh sw "$HOME/1109-review/sw" groot
```

`build.sh`는 `local/1109-스코프-구성요소:review` 태그를 사용한다. 원본 AI Worker Dockerfile은 원격 jazzy를 다시 받으므로 `rebuild/`에서는 복원한 AI Worker 소스를 직접 복사하도록 바꿨다. GR00T는 각 저장소의 ARM64 Dockerfile을 사용하며 로컬 wheel이 없으면 TorchCodec을 소스에서 빌드한다. 이미지 빌드만으로 현장 마운트와 ROS 추가 패키지가 적용되지는 않는다. 각 묶음의 가이드에 따라 경로, 장치, 포트, 이미지 태그를 확인한다. 기존 Compose 파일을 그대로 실행하면 원본 장비 경로와 컨테이너 이름을 사용할 수 있다.

## 포함하지 않은 항목

모델 가중치·체크포인트, 학습·수집 데이터, 녹화물, rosbag, Docker 이미지와 레이어, 인증 정보, 캐시, 빌드 산출물 대부분을 제외했다. 로봇 형상과 Nav2 지도는 구동 설정으로, SW에서 실제 서비스하던 웹 자산은 화면 재현용으로 남겼다. 모델 목록은 다운로드 확인 기록, Hugging Face 캐시 이름과 로컬 디렉터리명에서 만들었다. 원격 접근 권한은 별도로 필요하다.

외부 의존성 중 일부는 브랜치나 패키지 저장소의 현재 버전을 참조한다. 과거 컨테이너와 동일한 바이너리 재생성은 보장하지 않는다. 현장 지도·카메라 시리얼·사내 소스와 경로가 있으므로 내부에서만 검토한다.
