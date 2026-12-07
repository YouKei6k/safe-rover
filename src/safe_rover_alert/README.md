# SAFE ROVER 현장 경고 (F-09)

## 입력과 출력

- 입력: `/safe_rover/risk` (`safe_rover_interfaces/msg/Risk`)
- 부저 명령: `/ros_robot_controller/set_buzzer` (`ros_robot_controller_msgs/msg/BuzzerState`)
- 부저 상태: `/safe_rover/alarm_status` (`std_msgs/msg/String`, `READY` 또는 `ALARM_UNAVAILABLE`, 1초 주기)

Vision 쪽에서 같은 사건의 중복을 10초 동안 억제하므로, 수신한 주의·위험 메시지마다 부저를 한 번 울립니다.

| 위험 등급 | 부저 패턴 | 상태 코드 |
| --- | --- | --- |
| 주의 | 짧게 2회 | 현재 부저 연결 상태 발행 |
| 위험 | 길게 3회 | 현재 부저 연결 상태 발행 |
| 부저 제어 구독자 없음 | 부저 명령은 보내지 않음 | `ALARM_UNAVAILABLE` |

부저 제어 구독자가 늦게 시작하면, 위험 상태가 유지되는 동안 0.5초마다 확인하고 연결된 뒤 한 번 경고합니다. `/safe_rover/alarm_status`에는 `READY` 또는 `ALARM_UNAVAILABLE`을 1초마다 보냅니다. `READY`는 ROS 토픽 구독자가 있다는 뜻이며, 실제 부저 소리 출력 여부를 보장하지 않습니다. 현재 LED 제어는 포함하지 않았습니다.

## 실행

ROS_DOMAIN_ID=27로 설정하고 rosbridge와 같은 ROS 도메인에서 실행합니다. ROS 2 워크스페이스에서 의존 패키지가 설치되어 있고 `safe_rover_interfaces`를 빌드한 뒤:

```bash
export ROS_DOMAIN_ID=27
ros2 run safe_rover_alert field_alarm
```

## 터미널에서 부저 시험

컨트롤러 부저 노드가 실행 중인 ROS 2 환경에서 아래 명령을 실행합니다.

```bash
export ROS_DOMAIN_ID=27
ros2 run safe_rover_alert buzzer_test
```

- `1`: 짧게 2회 울립니다.
- `2`: 길게 3회 울립니다.
- `0`: 시험 프로그램을 종료합니다.

각 입력 후 부저 토픽의 구독자를 최대 3초 동안 찾습니다. 구독자가 없으면 부저 명령을 보내지 않고 오류를 표시합니다.

부저 노드가 없을 때 `/safe_rover/alarm_status`에 `ALARM_UNAVAILABLE`이 1초마다 발행됩니다. 관리자 프로그램은 해당 토픽을 구독해 경고와 기록을 표시할 수 있습니다.

## 확인할 제한 사항

- 부저 제어 노드의 활성 여부는 해당 토픽에 구독자가 있는지로 판단합니다. ROS 그래프에 구독자가 있다고 해서 실제 부저 회로나 음량까지 정상임을 보장하지는 않으므로, 로봇에서 소리를 확인해야 합니다.
- 패턴 길이와 주파수는 초안 값이며 시연 환경에서 확인 후 조정합니다.
- 외부 경광 LED는 현재 구현 범위에 포함하지 않았습니다.