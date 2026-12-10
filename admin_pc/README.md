# SAFE ROVER 관리자 프로그램

브라우저 화면에서 `roslibjs`로 rosbridge WebSocket에 연결합니다. 화면은 ROS 위험·순찰·부저 상태와 압축 영상을 받고, 이벤트 기록을 PC에 저장할 수 있습니다.

## Windows에서 실행

PowerShell에서 저장소의 `admin_pc` 폴더로 이동해 아래 명령을 차례로 실행합니다. PowerShell 실행 정책 때문에 `npm` 대신 `npm.cmd`를 사용합니다.

```powershell
cd C:\Users\COMPUTER\safe-rover\admin_pc
npm.cmd install
npm.cmd run dev
```

터미널에 표시된 `http://127.0.0.1:5173` 주소를 Chrome에서 엽니다. 화면을 보는 동안 개발 서버 터미널을 열어둡니다. ROS 노드가 아직 준비되지 않아도 **샘플 주의**, **샘플 위험** 버튼으로 화면과 기록을 미리 볼 수 있습니다. 샘플은 로봇에서 수신한 실제 데이터가 아닙니다.

## ROS 연결

화면 위쪽 주소를 JetRover의 rosbridge 주소로 설정하고 **ROS 연결**을 누릅니다. 기본값은 `ws://192.168.0.7:9090`입니다. IP가 바뀌면 수정합니다. rosbridge와 부저 노드는 `ROS_DOMAIN_ID=27`로 실행합니다. 카메라·위험·탐지 퍼블리셔도 같은 도메인으로 맞춰야 합니다. 연결이 끊기면 화면에 끊김을 표시하고 5초 간격으로 자동 재연결합니다. 사용자가 직접 연결을 해제하면 자동 재연결을 중지합니다.

| 토픽 | 메시지 형식 | 용도 |
| --- | --- | --- |
| `/safe_rover/risk` | `safe_rover_interfaces/msg/Risk` | 현재 위험 표시와 기록 |
| `/safe_rover/status` | `safe_rover_interfaces/msg/PatrolStatus` | 순찰 상태와 지점 |
| `/safe_rover/alarm_status` | `std_msgs/msg/String` | `READY` / `ALARM_UNAVAILABLE` 상태 |
| `/safe_rover/detections` | `safe_rover_interfaces/msg/DetectionArray` | 영상 위 감지 상자 표시 |
| `/depth_cam/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | 영상 표시 및 위험 순간 캡처 |

카메라 토픽은 `/depth_cam/rgb/image_raw/compressed`이며, `/safe_rover/detections` 메시지의 640×360 좌표를 영상 위에 겹쳐 표시합니다. `no_helmet`, `no_vest` 상자는 빨간색입니다. 카메라 수신 여부와 탐지 메시지 수신 여부는 별도 표시됩니다. 탐지 토픽에 메시지가 없으면 화면은 상자를 만들지 않으며, 로봇에서 카메라와 탐지 노드 및 해당 토픽이 실제로 실행 중이어야 합니다. 전체 화면 버튼으로 영상을 확대할 수 있습니다.

## 순찰 제어

ROS 연결 후 `/safe_rover/status`에서 최근 상태를 받아야 순찰 버튼이 활성화됩니다. **순찰 시작**은 `/safe_rover/patrol` 액션에 `points: []`, `laps: 0`을 보내 구성된 모든 지점을 계속 순찰하도록 요청합니다. **일시 정지**는 현재 액션을 취소하고, **재개**는 같은 `/safe_rover/patrol` 액션 목표를 다시 보내고, 순찰 노드는 일시 정지(PAUSED) 상태에서 목표를 받으면 마지막 지점부터 이어갑니다(12/7 결정, `/safe_rover/resume` 서비스는 쓰지 않음). 실제 버튼 상태는 `/safe_rover/status`의 `PatrolStatus.state`를 따릅니다. 상태 메시지가 3초 이상 오지 않으면 제어 버튼이 비활성화됩니다.

rosbridge는 로봇과 같은 `ROS_DOMAIN_ID=27`에서 실행해야 합니다. 순찰 액션은 취소 전까지 유지되므로, rosbridge가 `send_action_goals_in_new_thread` 설정을 제공하면 `true`로 실행하세요. 그렇지 않으면 액션 처리 중 다른 rosbridge 요청이 지연될 수 있습니다. 실제 로봇에서 시작·취소·재개를 확인한 뒤 현장 시연에 사용합니다.

JetRover에서 제공되는 rosbridge launch가 해당 인자를 지원하면 다음처럼 실행합니다.

```bash
ROS_DOMAIN_ID=27 ros2 launch rosbridge_server rosbridge_websocket_launch.xml send_action_goals_in_new_thread:=true
```

### 메모리를 아끼는 실행 (rosapi 없이)

관리자 화면은 rosapi(토픽 목록 조회 같은 부가 기능)를 쓰지 않으므로 rosbridge만 실행해도 됩니다. 로봇 메모리가 부족할 때 위 명령 대신 사용합니다.

```bash
ROS_DOMAIN_ID=27 ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:=9090 -p send_action_goals_in_new_thread:=true
```

실행한 뒤 `ROS_DOMAIN_ID=27 ros2 node list`에 `/rosbridge_websocket`만 있고 `/rosapi`가 없으면 정상입니다. `ROS_DOMAIN_ID=27 ros2 param get /rosbridge_websocket send_action_goals_in_new_thread`의 결과가 `True`가 아니면 이 rosbridge 버전은 해당 설정을 지원하지 않는 것입니다. 그래도 연결과 화면 표시는 동작합니다.

## 위험 기록 및 파일 저장

- 이벤트 기록은 Chrome 프로필의 로컬 저장소에 보관됩니다.
- **CSV 내보내기**는 기록을 CSV로 다운로드합니다.
- **저장 폴더 선택**에서 폴더를 고르면, 위험 메시지 시각과 가장 가까운 최근 압축 영상 프레임을 JPG로 저장합니다.
- 캡처 경로에는 선택한 폴더 이름과 파일명이 기록됩니다. 브라우저 보안상 PC의 절대 경로는 읽지 않습니다.
- Chrome을 다시 열면 저장 폴더를 다시 선택해야 할 수 있습니다.
- 최대 250건의 이벤트를 브라우저 로컬 저장소에 보관하고, 화면에서 전체 목록과 설명·캡처·출처를 확인할 수 있습니다. 같은 내용의 위험 메시지도 각각 기록합니다.
- **순찰 전에 저장 폴더를 먼저 선택하세요.** 폴더를 선택하지 않으면 화면 위에 빨간 글씨로 `폴더 미선택 · 저장 대기 N건`이 표시됩니다. 이때 받은 위험은 브라우저 기록에만 남고, 폴더를 선택하는 순간 risks.csv에 발생 순서대로 한꺼번에 저장됩니다. 지난 순간의 영상은 남아 있지 않아서 이런 기록의 PC 캡처 경로는 `저장 폴더 미선택`으로 남습니다.
- `level 0`이라도 유형이 있는 메시지(예: `NEED_CHECK`, 보호구 확인 필요)는 등급을 올리지 않고 **확인 필요**로 기록합니다(F-04 규칙). 유형이 없는 `level 0`은 정상 표시만 하고 기록하지 않습니다.
- risks.csv와 CSV 내보내기의 발생시각은 PC 현지 시각(`2026-12-08 15:22:08` 형식)입니다.
- **샘플 주의 / 샘플 위험 / 샘플 확인 필요** 버튼 기록도 risks.csv에 저장되며, 출처 칸이 `샘플`이라 실제 기록과 구분됩니다. 샘플은 캡처를 만들지 않습니다.

## 부저 상태 및 제어 범위

`field_alarm.py`는 `/safe_rover/alarm_status`에 매초 `READY` 또는 `ALARM_UNAVAILABLE`을 발행합니다. 현재 `READY`는 부저 ROS 토픽에 구독자가 있음을 뜻하며, 실제 부저 회로가 정상 작동한다는 보장은 아닙니다. 실제 소리는 하드웨어 시험으로 확인해야 합니다.

주의는 짧게 2회, 위험은 길게 3회 울립니다. 관리자 화면은 부저 상태를 표시하며 ROS로 부저 소리를 직접 제어하지 않습니다. LED 제어는 아직 연결하지 않았습니다.
