# MANUS 오른손으로 RH5DG2-E2R-T1 조종하기

Ubuntu 22.04 / ROS 2 Humble에서 공식 MANUS publisher의 오른손 프레임을 받고, Bench2Dex DexPilot의 13개 능동 관절 목표를 RS485로 보낸다. 실물 시험에 사용한 도메인은 42, 토픽은 `/manus_glove_0`, 장치 ID는 1, 통신 속도는 115200 baud다.

## 다음날 켜기

손 전원과 FTDI RS485 어댑터, MANUS 동글을 연결하고 오른손 장갑을 켠다. 이 PC의 새 복제본에 Python 환경, 오른손 모델, 시험 때의 MANUS 보정 설정을 준비해 두었다.

**터미널 1 — 장갑 publisher**

```bash
cd ~/Bench2Dex-manus-rh5dg2
hardware/rh5dg2/run publisher
```

이미 같은 도메인에서 publisher가 실행 중이면 위 명령은 이를 알려주고 종료한다. 새로 시작한 경우에는 이 터미널을 열어 둔다.

**터미널 2 — 실물 손 조종**

```bash
cd ~/Bench2Dex-manus-rh5dg2
hardware/rh5dg2/run all --move
```

첫 프레임부터 현재 실측 각도에서 장갑 자세를 향해 움직이므로 시작 전에 손 주변을 비워 둔다. **종료는 제어 터미널에서 Ctrl+C**다. 새 목표 송신이 끝나고 손은 마지막으로 받은 목표를 유지한다. 직접 기동한 장갑 publisher도 종료할 때는 첫 터미널에서 Ctrl+C를 누른다.

## 입력·출력 따로 확인하기

| 명령 | 확인할 값 |
| --- | --- |
| `hardware/rh5dg2/run read` | 실물 손에서 각각 읽은 13개 기계각 `actual_deg` |
| `hardware/rh5dg2/run index --seconds 5` | 오른손 검지 굽힘 `input_deg`, 변환 결과 `desired_deg`, 쓰기 횟수 0 |
| `hardware/rh5dg2/run all --seconds 5` | 실제 스켈레톤에서 계산한 13축 목표와 장갑 손끝 간격 |
| `hardware/rh5dg2/run nudge` | **실물 이동.** 검지 뿌리에만 약 2°를 보내고 13축 전후 각도, 목표 레지스터, ACK를 출력 |
| `hardware/rh5dg2/run index --move` | **실물 이동.** 검지 뿌리에만 송신. `--seconds 60`을 덧붙이면 자동 종료 |

구동 중에는 다른 프로그램이 같은 포트를 열지 않도록 한다. 어댑터가 여러 개면 `RH5DG2_PORT=/dev/serial/by-id/…`로 해당 장치를 고른다. ROS 토픽이 달라지면 `--topic /토픽`으로 지정한다. `side=Right`만 처리한다.

## 입력에서 실측까지

- **ROS 입력** — `manus_ros2_msgs/msg/ManusGlove`의 노드 ID와 부모·체인·관절 이름을 확인해 25개 위치를 미터로 읽는다. 노드 0의 손목 쿼터니언은 xyzw다. 이 publisher는 손목 추적을 끈 상태로도 손가락 데이터를 발행한다. 원시 센서 방향은 손목 회전에 대입하지 않는다.
- **좌표** — 실물 publisher에서 손가락 길이 방향은 +Z, 검지 쪽은 −X다. 오른손 URDF의 영 자세에서 손가락은 +Z, 검지는 새끼 쪽에서 +Y 방향이며, 뿌리를 굽히면 끝점이 +X로 이동한다. `bridge_frame`은 위치를 `(z, −x, y)`로 변환하고 손목 회전행렬에도 같은 기저 변환을 적용한다. 이후 기존 `RetargetBridge`가 25→21 노드 선택, 손목 중심화, MANO 회전 및 YAML의 크기 보정을 적용한다.
- **목표** — `teleop/hand_cfgs/rh5dg2.yml`과 Bench2Dex의 `Right_Hand.urdf`를 그대로 사용한다. 출력 18개에서 13개 능동 관절을 이름으로 선택하고, URDF 운동 범위의 비율을 제조사 표 35의 기계각 범위에 대응시킨다. 검지·중지의 `pitch`가 뿌리 굽힘, `mcp`가 좌우 벌림이다. 각도 단위는 송수신 로그에서 °, 레지스터에서 0.1°다.
- **직렬 통신** — 쓰기는 1080–1092, 실측은 1136–1148이다. 검지 단독 모드는 1084 한 단어만 쓴다. 13축 모드는 첫 블록 쓰기 직후 목표 13개를 다시 읽어 대조한다. 제어 중 실측은 한 축씩 순환하며 시작과 종료에는 전 축을 읽는다. 지연·체크섬·ACK 오류 시 구동 루프가 종료된다.
- **갱신과 중단** — DDS는 keep-last 1, best effort, volatile이다. Humble에서 DDS 발행 시각을 읽고 계산 후에도 유효 시간을 검사한다. 제어 주기는 50ms, 허용 프레임 나이는 150ms, 최대 목표 변화율은 약 30°/s다. 새 메시지가 없으면 쓰기를 멈춘다. 동일한 입력이 반복 발행되어도 150ms를 넘으면 추가 송신을 중단한다.

레지스터 순서는 새끼 뿌리, 약지 뿌리, 중지 뿌리, 중지 벌림, 검지 뿌리, 검지 벌림, 새끼 중간, 약지 중간, 중지 중간, 검지 중간, 엄지 회전, 엄지 첫 굽힘, 엄지 두 번째 굽힘이다. [RH5DG2 사용자 설명서 V1.4](https://en.inspire-robots.com/wp-content/uploads/2026/09/RH5DG2-User-Manual-V1.4.pdf) · [Bench2Dex 오른손 URDF](https://huggingface.co/datasets/Bench2Dex/Assets/blob/bf65215f844d1fca30750e4cc70d7266650abf0a/URDF-Zoo/ur5%2BRH5DG2/urdf/Right_Hand.urdf)

## 실물에서 확인한 값

| 시험 | 관측 |
| --- | --- |
| 검지 단일 명령 | 실측 89.1° → 목표 91.1° → 0.4초 후 실측 90.4°. 목표 재조회 91.1°, ACK 1 |
| 검지 굽힘·펴기 | 실측 165.2° → 111.9° → 165.2°. 60초간 다른 12축에 쓴 명령 0건, 시험 전후 다른 축 최대 변화 0.0° |
| 손 펴기 → 주먹 | 검지 뿌리 165.1° → 105.6°, 중지 뿌리 165.1° → 110.8° |
| 검지·중지 벌리기 | 장갑 두 끝 간격 133.4mm일 때 실물 벌림각은 검지 −14.2°, 중지 +5.2° |
| 엄지·검지 핀치 | 장갑 끝 간격 6.6mm 부근에서 실물 검지 뿌리 92.9°, 엄지 회전 160.8°. 실물 손끝 접촉력은 측정하지 않았다 |

100초 실물 시험에서 1,967프레임을 처리하고 1,391회 목표를 썼다. 모든 축에서 151회 이상 실제 각도를 읽었다. 위 자세의 여러 실측값은 해당 자세 주변 약 한 번의 13축 순회에서 가져왔다. 로컬 기록은 `.runtime/runs/index.jsonl`과 `.runtime/runs/all.log`에 있다.

## 다시 설치하거나 진단할 때

같은 PC에서 복제본을 새로 만든 경우 루트에서 `hardware/rh5dg2/setup`을 실행한다. 이 스크립트는 시스템 Python 3.10 기반 가상환경, CPU PyTorch, dex-retargeting 0.4.6, 고정 리비전의 오른손 URDF와 참조 메시 27개를 설치한다. `run`은 이 PC에 설치된 MANUS SDK/ROS 2 이미지 `dexhand-teleop:manus-3.1.1`을 사용한다. 보정 설정은 이 복제본의 `.runtime/manus-config`에 있다. `teleop/manus_bin` 실행 파일이나 Isaac Sim은 필요하지 않다.

문제가 생기면 5초 무동작 실행의 마지막 줄에서 `frames`·`computed`를 본다. `frames=0`이면 토픽·도메인·오른손 연결을 확인하고, `frames>0`인데 `computed=0`이면 `rejected`와 노드 정보를 확인한다. 계산과 송신이 정상이면 `sent_deg`와 이름이 붙은 `measured_deg`를 대조한다. 직렬 오류에는 해당 레지스터 주소가 포함된다.
