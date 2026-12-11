# SAFE ROVER 자율 순찰 실행 방법

출발점 → a → b → c → d → e → 출발점을 돈다. 지점마다 1초 멈추고, 다음 지점 쪽으로 회전한 뒤 이동한다.

> ⚠️ 비상 정지는 **로봇 전원 스위치**다. 순찰 중에는 터미널 1의 `Ctrl+C`로 취소하고, 바로 멈추지 않으면 전원을 끈다.

## 사용하는 터미널

| 터미널 | 위치 | 하는 일 |
|---|---|---|
| 터미널 1 | 로봇 (SSH 접속) | 순찰 시작 |
| 터미널 2 | 로봇 (SSH 접속) | 내비게이션 실행, 순찰하는 동안 켜 둠 |
| 터미널 3 | 내 PC (PowerShell) | 파일 보내기 |

로봇의 유선 주소는 `192.168.0.9`, Wi-Fi 주소는 `192.168.0.7`이다. 아래 명령은 유선 기준이다.

## 1. 로봇을 켤 때마다 한 번

**터미널 3 (PC)**: Wi-Fi를 끄고 랜선으로만 통신한다. 랜선을 꽂은 상태에서 실행한다.

```powershell
ssh -t hiwonder@192.168.0.9 "sudo systemctl stop hw_wifi.service && sudo ip link set wlan0 down"
```

**터미널 1, 터미널 2 (PC에서 각각 입력)**: 로봇에 접속한다.

```powershell
ssh hiwonder@192.168.0.9
```

**터미널 1 (로봇)**: 자동 실행되는 제조사 앱을 끈다. 켜져 있으면 메모리가 부족하고 장치가 충돌한다.

```bash
sudo systemctl stop start_app_node.service
```

**터미널 1 (로봇)**: 목록에 `jetrover` 컨테이너가 있는지 확인한다.

```bash
docker ps
```

로봇을 재부팅하면 Wi-Fi와 제조사 앱은 다시 켜진다.

## 2. 지도나 좌표, 코드를 고쳤을 때만

**터미널 3 (PC)**: 파일을 로봇으로 보낸다.

```powershell
scp -r "C:\Users\COMPUTER\safe-rover\src\safe_rover_patrol\launch" "C:\Users\COMPUTER\safe-rover\src\safe_rover_patrol\maps" hiwonder@192.168.0.9:/tmp/
```

**터미널 2 (로봇)**: 컨테이너 안으로 복사한다. 내비게이션이 켜져 있으면 먼저 `Ctrl+C`로 끈다.

```bash
docker cp /tmp/launch/. jetrover:/home/ubuntu/safe_rover_nav/ && docker cp /tmp/maps/. jetrover:/home/ubuntu/ros2_ws/src/slam/maps/
```

## 3. 내비게이션 실행

1. 이미 켜져 있으면 터미널 2에서 `Ctrl+C`로 끈다. 두 개를 동시에 켜지 않는다.
2. 로봇을 바닥 테이프(출발점)에 맞추고 방을 똑바로 바라보게 놓는다.
3. **터미널 2 (로봇)** 에 입력한다.

```bash
docker exec -it -e ROS_DOMAIN_ID=27 -e ROS_LOCALHOST_ONLY=0 -e need_compile=True -e LIDAR_TYPE=G4 -e MACHINE_TYPE=JetRover_Mecanum -e HOST=/ -e MASTER=/ jetrover /bin/zsh -c "source /opt/ros/humble/setup.zsh && source /home/ubuntu/ros2_ws/install/setup.zsh && ros2 launch /home/ubuntu/safe_rover_nav/virtual_nav.launch.py"
```

4. 1분 동안 로봇을 건드리지 않는다. 이때 자이로 오차를 재서 방향을 보정한다.

로봇은 손으로 옮긴 것을 알지 못한다. **손으로 옮겼다면 3번을 처음부터 다시 한다.**

## 4. 순찰 시작 (⚠️ 로봇이 움직임)

한 사람은 전원 스위치와 랜선을, 한 사람은 터미널을 맡는다. 아래 명령은 모두 **터미널 1 (로봇)** 에 입력한다.

한 바퀴 돌고 출발점으로 복귀:

```bash
docker exec -it -e ROS_DOMAIN_ID=27 -e ROS_LOCALHOST_ONLY=0 jetrover /bin/zsh -c "source /opt/ros/humble/setup.zsh && source /home/ubuntu/ros2_ws/install/setup.zsh && python3 /home/ubuntu/safe_rover_nav/patrol.py"
```

a, b만 가고 멈추기:

```bash
docker exec -it -e ROS_DOMAIN_ID=27 -e ROS_LOCALHOST_ONLY=0 jetrover /bin/zsh -c "source /opt/ros/humble/setup.zsh && source /home/ubuntu/ros2_ws/install/setup.zsh && python3 /home/ubuntu/safe_rover_nav/patrol.py a b --no-return"
```

| 출력 | 뜻 |
|---|---|
| `ARRIVED a` | a 도착 |
| `DONE` | 순찰 끝 |
| `a not reached, try 1 of 3` | 길이 막힘. 3초 뒤 다시 시도하고, 3번 실패하면 멈춤 |
| `CANCEL NOT SENT`, `CANCEL NOT CONFIRMED` | 취소 실패. **바로 전원 스위치를 끈다** |

출발점으로 돌아오면 로봇은 방을 등지고 멈춘다. 다시 순찰하려면 3번부터 한다.

## 5. 끝낼 때

터미널 2에서 `Ctrl+C`를 누른다.

## 순찰 지점 바꾸기

[launch/patrol_points.yaml](launch/patrol_points.yaml)의 숫자를 고친 뒤 2번 → 3번 → 4번을 한다. 단위는 m이고, x가 커지면 오른쪽, y가 커지면 방 안쪽이다.

| 지점 | x | y |
|---|---|---|
| 출발점 | 1.90 | -1.75 |
| a | 1.90 | 0.25 |
| b | 0.40 | 0.75 |
| c | 0.40 | 2.40 |
| d | 2.47 | 2.40 |
| e | 2.47 | 0.75 |

지도에서 주행할 수 있는 곳은 방(x 0~2.9, y 0~2.85)과 통로(x 1.6~2.2, y -2.4~0)다. 벽에서 30cm 이상 떨어진 곳으로 정한다.

## 파일

| 파일 | 역할 |
|---|---|
| [launch/patrol_points.yaml](launch/patrol_points.yaml) | 출발점과 순찰 지점 좌표, 정지 시간 |
| [launch/patrol.py](launch/patrol.py) | 지점을 차례로 도는 순찰 프로그램 |
| [launch/virtual_nav.launch.py](launch/virtual_nav.launch.py) | 로봇 구동부, LiDAR, Nav2 실행 |
| [launch/heading_hold.py](launch/heading_hold.py) | 자이로 오차로 방향이 틀어지는 것을 보정 |
| [maps/virtual_map_v4.yaml](maps/virtual_map_v4.yaml) | 가상 지도 |

## 로봇에 이미 해 둔 설정 (다시 할 필요 없음)

컨테이너를 새로 만들었을 때만 필요하다. 제조사 LiDAR 필터가 측정 시각을 잘못 바꿔서 Nav2가 LiDAR 값을 버리는 문제가 있었다. 그래서 컨테이너의 `/home/ubuntu/ros2_ws/src/peripherals/config/lidar_filters_config_g4.yaml`을 아래 내용으로 바꿨다. 원본은 같은 폴더의 `lidar_filters_config_g4.yaml.bak_20261210`이다.

```yaml
/**:
  ros__parameters:
    filter1:
      name: box_filter
      type: laser_filters/LaserScanRangeFilter
      params:
        use_message_range_limits: false
        lower_threshold: 0.12
        upper_threshold: 16.0
        lower_replacement_value: -.inf
        upper_replacement_value: .inf
    # InPlace: LaserScanAngularBoundsFilter rounds header.stamp to 128 s. Keep after the range filter so cut beams do not become inf.
    filter2:
      name: cut_rear_right
      type: laser_filters/LaserScanAngularBoundsFilterInPlace
      params:
        lower_angle: -3.2
        upper_angle: -1.6
    filter3:
      name: cut_rear_left
      type: laser_filters/LaserScanAngularBoundsFilterInPlace
      params:
        lower_angle: 1.6
        upper_angle: 3.2
```
