import * as ROSLIB from 'roslib';

const DEFAULTS = {
  bridgeUrl: 'ws://192.168.0.7:9090',
  riskTopic: '/safe_rover/risk',
  statusTopic: '/safe_rover/status',
  alarmTopic: '/safe_rover/alarm_status',
  detectionTopic: '/safe_rover/detections',
  imageTopic: '/depth_cam/rgb/image_raw/compressed',
  // 12/15: 화면 영상은 web_video_server(로봇 8080 포트, C++)로 받고, rosbridge 영상은 위험 캡처용으로만 2초에 1장
  videoPort: 8080,
  videoQuery: 'topic=/depth_cam/rgb/image_raw&type=mjpeg&quality=50&width=320&height=180',
  captureThrottleMs: 2000,
  patrolAction: '/safe_rover/patrol',
};
const PATROL_STATE = { IDLE: 0, PATROLLING: 1, PAUSED: 2, DONE: 3, ERROR: 4 };
const STORAGE_KEY = 'safe-rover-admin-events-v1';
const $ = (id) => document.getElementById(id);

const state = {
  ros: null,
  topics: [],
  patrolAction: null,
  patrolGoalId: null,
  goalSentAt: 0,        // 마지막으로 목표를 보낸 시각 (12/15)
  cancelRequested: false,
  disconnecting: false,
  autoReconnectEnabled: false,
  reconnectTimer: null,
  latestPatrol: null,
  latestRisk: null,
  latestFrames: [],
  latestDetections: [],
  lastDetectionAt: 0,
  detectionConnectedAt: 0,
  lastFrameAt: 0,
  videoStream: false,   // true: web_video_server 스트림을 화면에 표시 중 / false: rosbridge 영상으로 표시(예전 방식)
  lastPatrolAt: 0,
  lastAlarmAt: 0,
  alarmStatus: null,
  lastAlarmStatus: null,
  directoryHandle: null,
  csvWriteQueue: Promise.resolve(),
  events: loadEvents(),
  frameCount: 0,
};

function loadEvents() {
  try {
    const saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || '[]');
    return Array.isArray(saved) ? saved.slice(0, 250) : [];
  } catch {
    return [];
  }
}

function saveEvents() {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(state.events.slice(0, 250)));
  } catch {
    setConnectionMessage('브라우저 저장 공간이 부족해 기록을 저장하지 못했습니다. CSV로 내보내세요.');
  }
  renderEvents();
}

function setConnectionMessage(message) {
  $('connectionMessage').textContent = message;
}

function clearReconnectTimer() {
  if (state.reconnectTimer !== null) {
    window.clearTimeout(state.reconnectTimer);
    state.reconnectTimer = null;
  }
}

function scheduleReconnect() {
  if (!state.autoReconnectEnabled || state.reconnectTimer !== null) return;
  setConnectionMessage('ROSBridge 연결이 끊겼습니다. 5초 후 자동 재연결을 시도합니다.');
  state.reconnectTimer = window.setTimeout(() => {
    state.reconnectTimer = null;
    if (!state.autoReconnectEnabled) return;

    if (state.ros?.isConnected) return;
    if (state.ros) {
      const staleRos = state.ros;
      state.ros = null;
      state.topics.forEach((topic) => topic.unsubscribe());
      state.topics = [];
      state.patrolAction = null;
      state.patrolGoalId = null;
      state.cancelRequested = false;
      staleRos.close();
      setRosConnected(false);
    }

    setConnectionMessage('ROSBridge 자동 재연결을 시도합니다.');
    connectRos({ automatic: true });
  }, 5000);
}

function setRosConnected(connected) {
  $('robotConnection').textContent = connected ? '연결됨' : '연결 끊김';
  $('connectionBadge').classList.toggle('connected', connected);
  $('connectionBadge').innerHTML = `<span class="pill-dot"></span>${connected ? 'ROS 연결됨' : 'ROS 연결 전'}`;
  $('connectButton').textContent = connected ? '연결 해제' : 'ROS 연결';
  if (!connected) {
    resetLiveData();
    state.latestPatrol = null;
    state.lastPatrolAt = 0;
    state.lastAlarmAt = 0;
    $('patrolState').innerHTML = '<i class="state-dot idle"></i>상태 대기';
    $('currentPoint').textContent = '--';
    $('lastStatusTime').textContent = '--:--:--';
    $('alarmState').textContent = '상태 수신 대기';
    $('alarmStateBadge').textContent = '대기';
    $('alarmStateBadge').className = 'device-state';
  }
  renderPatrolControls();
}

function setCameraState(text, connected = false) {
  $('cameraState').innerHTML = `<span class="tiny-green ${connected ? 'connected-dot' : ''}"></span>${escapeHtml(text)}`;
}

function setDetectionState(text, status = 'waiting') {
  const indicator = $('detectionState');
  indicator.textContent = text;
  indicator.className = `detection-state ${status}`;
}

function resetLiveData() {
  state.latestFrames = [];
  state.latestDetections = [];
  state.lastFrameAt = 0;
  state.lastDetectionAt = 0;
  state.detectionConnectedAt = 0;
  state.videoStream = false;
  $('liveImage').onerror = null;
  $('liveImage').removeAttribute('src');
  $('liveImage').hidden = true;
  $('videoPlaceholder').hidden = false;
  $('videoPlaceholder').querySelector('strong').textContent = '영상 연결 대기';
  $('videoPlaceholder').querySelector('p').textContent = `기본 카메라 토픽은 ${DEFAULTS.imageTopic} 입니다`;
  $('imageDimensions').textContent = '해상도 --';
  $('imageRate').textContent = 'FPS --';
  setCameraState('카메라 토픽 대기');
  setDetectionState('탐지 토픽 대기', 'waiting');
  renderDetectionOverlay();
  renderPpeStatus();
}

function stampToDate(stamp) {
  if (stamp && Number(stamp.sec)) {
    return new Date(Number(stamp.sec) * 1000 + Number(stamp.nanosec || 0) / 1e6);
  }
  return new Date();
}

function displayTime(date) {
  return date.toLocaleTimeString('ko-KR', { hour12: false });
}

function riskLevel(level) {
  if (Number(level) === 1) return { label: '주의', code: 'CAUTION', className: 'caution' };
  if (Number(level) === 2) return { label: '위험', code: 'DANGER', className: 'danger' };
  return { label: '정상', code: 'NORMAL', className: 'normal' };
}

function onPatrolStatus(message) {
  state.latestPatrol = message;
  state.lastPatrolAt = Date.now();
  // 12/15: 위험 정지(risk_stop)처럼 다른 노드가 목표를 취소하면 rosbridge가 이 화면에 결과를 안 줄 수 있음
  // → 순찰 노드가 PAUSED/DONE/ERROR인데 보낸 지 3초가 지난 목표가 남아 있으면 끝난 것으로 보고 재개 버튼을 풂
  if (state.patrolGoalId && Number(message.state) !== PATROL_STATE.PATROLLING && Date.now() - state.goalSentAt > 3000) {
    state.patrolGoalId = null;
    state.cancelRequested = false;
  }
  const names = ['대기', '순찰 중', '일시 정지', '완료', '오류'];
  const name = names[Number(message.state)] || `알 수 없음 (${message.state})`;
  $('patrolState').innerHTML = `<i class="state-dot ${Number(message.state) === 1 ? 'active' : Number(message.state) === 4 ? 'danger-dot' : 'idle'}"></i>${name}`;
  $('currentPoint').textContent = message.current_point || '--';
  $('controlStatusText').textContent = `현재 상태: ${name}`;
  $('lastStatusTime').textContent = displayTime(new Date());
  renderPatrolControls();
}

function renderPatrolControls() {
  const connected = Boolean(state.ros && state.patrolAction);
  const statusFresh = Boolean(state.lastPatrolAt && Date.now() - state.lastPatrolAt <= 3000);
  const patrolState = state.latestPatrol ? Number(state.latestPatrol.state) : PATROL_STATE.IDLE;
  const goalActive = Boolean(state.patrolGoalId);
  $('startPatrolButton').disabled = !connected || !statusFresh || goalActive || ![PATROL_STATE.IDLE, PATROL_STATE.DONE, PATROL_STATE.ERROR].includes(patrolState);
  $('pausePatrolButton').disabled = !connected || !statusFresh || state.cancelRequested || (patrolState !== PATROL_STATE.PATROLLING && !goalActive);
  $('resumePatrolButton').disabled = !connected || !statusFresh || goalActive || patrolState !== PATROL_STATE.PAUSED;
  $('homeButton').disabled = !connected || !statusFresh || goalActive || patrolState === PATROL_STATE.PATROLLING;   // 순찰 중이면 일시 정지 후 복귀
  $('controlLock').textContent = !connected ? 'ROS 연결 필요' : statusFresh ? '상태 확인됨' : '로봇 상태 대기';
  $('controlCommandStatus').textContent = !connected ? '제어 명령 대기' : statusFresh ? 'F-06 제어 인터페이스 연결' : '상태 토픽 수신 후 제어 가능';
}

function startPatrol(resume = false, home = false) {
  // 재개(C 방식, 12/7): 일시 정지 상태에서 같은 액션 목표를 다시 보내면 순찰 노드가 마지막 지점부터 이어감
  // 출발점 복귀: laps -1 이면 순찰 노드가 순찰 없이 복귀 지점으로만 이동
  const button = home ? 'homeButton' : resume ? 'resumePatrolButton' : 'startPatrolButton';
  const canceledMessage = home ? '출발점 복귀를 취소했습니다.' : '순찰 액션을 취소했습니다. 재개 버튼으로 이어서 진행할 수 있습니다.';
  if (!state.patrolAction || $(button).disabled) return;
  state.cancelRequested = false;
  let goalId = null;

  try {
    goalId = state.patrolAction.sendGoal(
      { points: [], laps: home ? -1 : 1 },   // 1: 한 바퀴 돈 뒤 출발점 복귀 → 완료(DONE), -1: 복귀만 (12/14)
      (result) => {
        if (state.patrolGoalId === goalId) state.patrolGoalId = null;
        const wasCanceled = state.cancelRequested || Number(state.latestPatrol?.state) === PATROL_STATE.PAUSED;
        state.cancelRequested = false;
        const message = wasCanceled
          ? canceledMessage
          : result.success
          ? (home ? '출발점 복귀 완료' : '순찰 액션 완료 (' + (result.completed_laps ?? 0) + '회)')
          : '순찰 액션 실패: ' + (result.reason || '원인 미상');
        setConnectionMessage(message);
        renderPatrolControls();
      },
      (feedback) => {
        if (feedback.current_point) $('currentPoint').textContent = feedback.current_point;
      },
      (error) => {
        if (state.patrolGoalId === goalId) state.patrolGoalId = null;
        const wasCanceled = state.cancelRequested || Number(state.latestPatrol?.state) === PATROL_STATE.PAUSED;
        state.cancelRequested = false;
        setConnectionMessage(wasCanceled
          ? canceledMessage
          : '순찰 액션 실패: ' + (error || '원인 미상'));
        renderPatrolControls();
      },
    );
    state.patrolGoalId = goalId;
    state.goalSentAt = Date.now();
    setConnectionMessage(home ? '출발점 복귀 명령을 보냈습니다.' : resume ? '재개 명령을 보냈습니다. 마지막 지점부터 이어서 순찰합니다.' : '순찰 시작 명령을 보냈습니다. 로봇 상태 토픽을 확인하세요.');
  } catch (error) {
    state.patrolGoalId = null;
    setConnectionMessage('순찰 시작 명령 실패: ' + error.message);
  }
  renderPatrolControls();
}

function pausePatrol() {
  if (!state.patrolAction || $('pausePatrolButton').disabled) return;
  try {
    if (state.patrolGoalId) state.patrolAction.cancelGoal(state.patrolGoalId);
    else state.patrolAction.cancelAllGoals();
    state.cancelRequested = true;
    setConnectionMessage('순찰 액션 취소 명령을 보냈습니다. 상태 토픽에서 일시 정지를 확인하세요.');
    renderPatrolControls();
  } catch (error) {
    setConnectionMessage('순찰 취소 명령 실패: ' + error.message);
  }
}
function resumePatrol() {
  startPatrol(true);
}

function onRisk(message, { sample = false } = {}) {
  const level = riskLevel(message.level);
  const receivedAt = stampToDate(message.header?.stamp);
  const previousRisk = state.latestRisk;
  state.latestRisk = message;
  // level 0이라도 유형이 있으면(NEED_CHECK) 등급은 올리지 않고 기록만 남김 (F-04 규칙, 12/8)
  const needCheck = Number(message.level) === 0 && Boolean(message.type);
  if (Number(message.level) === 0) {
    $('riskSummary').className = 'risk-summary neutral';
    $('riskLevelText').textContent = needCheck ? '확인 필요' : '정상';
    $('riskDescription').textContent = needCheck ? (message.description || '보호구 확인 필요') : '현재 위험 메시지가 없습니다';
    $('riskLevelCode').textContent = needCheck ? 'CHECK' : 'NORMAL';
    $('riskReceiveBadge').innerHTML = needCheck ? '<span></span>확인 필요 수신' : '<span></span>정상 수신';
    $('riskType').textContent = needCheck ? message.type : '--';
    $('riskDistance').textContent = needCheck && Number(message.distance) >= 0 ? `${Number(message.distance).toFixed(2)} m` : '-- m';
    $('riskTime').textContent = displayTime(receivedAt);
    $('riskPoint').textContent = state.latestPatrol?.current_point || '--';
    if (sample) state.latestRisk = previousRisk;
    if (!needCheck) return;
  } else {
    $('riskSummary').className = `risk-summary ${level.className}`;
    $('riskLevelText').textContent = level.label;
    $('riskDescription').textContent = message.description || '위험 이벤트를 수신했습니다';
    $('riskLevelCode').textContent = level.code;
    $('riskReceiveBadge').innerHTML = `<span></span>${level.label} 감지`;
    $('riskType').textContent = message.type || '--';
    $('riskDistance').textContent = Number(message.distance) >= 0 ? `${Number(message.distance).toFixed(2)} m` : '-- m';
    $('riskTime').textContent = displayTime(receivedAt);
    $('riskPoint').textContent = state.latestPatrol?.current_point || '--';
    if (sample) state.latestRisk = previousRisk;
  }

  const event = {
    id: crypto.randomUUID(), kind: '위험', timestamp: receivedAt.toISOString(), level: needCheck ? '확인 필요' : level.label,
    type: message.type || '', distance: Number(message.distance),
    point: state.latestPatrol?.current_point || '',
    robotImagePath: message.image_path || '', pcImagePath: '', description: message.description || '',
    source: sample ? '샘플' : 'ROS 2',
    csvPending: true,   // risks.csv에 아직 쓰지 않음 (폴더 미선택이면 폴더 선택 때 한꺼번에 씀)
  };
  state.events.unshift(event);
  saveEvents();
  if (sample) {
    writeRiskCsv(event);   // 샘플은 캡처 없이 CSV만 (출처: 샘플)
    return;
  }
  saveRiskCapture(event, message.header?.stamp)
    .catch((error) => {
      console.warn('위험 순간 캡처를 저장하지 못했습니다.', error);
      updateEvent(event.id, { pcImagePath: '저장 실패' });
    })
    .finally(() => writeRiskCsv(event));
}

function writeRiskCsv(event) {
  if (!state.directoryHandle) {
    renderFolderState();
    setConnectionMessage('저장 폴더를 선택하지 않아 risks.csv 저장을 미뤘습니다. 저장 폴더 선택을 누르면 밀린 기록을 저장합니다.');
    return;
  }
  updateEvent(event.id, { csvPending: false });   // 중복 쓰기 방지: 쓰기 전에 표시를 내리고, 실패하면 다시 올림
  appendRiskCsv(event).catch((error) => {
    updateEvent(event.id, { csvPending: true });
    console.error('risks.csv 저장 실패:', error);
    setConnectionMessage('위험 기록을 risks.csv에 저장하지 못했습니다: ' + error.message);
  });
}

async function flushPendingCsv() {
  const pending = state.events.filter((item) => item.csvPending).reverse();   // 오래된 기록부터
  let written = 0;
  for (const item of pending) {
    item.csvPending = false;
    try {
      await appendRiskCsv(item);
      written += 1;
    } catch (error) {
      item.csvPending = true;
      console.error('밀린 기록 risks.csv 저장 실패:', error);
      setConnectionMessage('밀린 기록을 risks.csv에 저장하지 못했습니다: ' + error.message);
      break;
    }
  }
  saveEvents();
  return written;
}

function renderFolderState() {
  const folder = $('folderState');
  if (state.directoryHandle) {
    folder.textContent = `${state.directoryHandle.name} 선택됨`;
    folder.className = 'folder-state';
    return;
  }
  const pending = state.events.filter((item) => item.csvPending).length;
  folder.textContent = pending ? `폴더 미선택 · 저장 대기 ${pending}건` : '폴더 미선택';
  folder.className = 'folder-state missing';
}

function onAlarmStatus(message) {
  const status = String(message.data || '').trim();
  state.alarmStatus = status;
  state.lastAlarmAt = Date.now();
  if (status === 'READY') {
    $('alarmState').textContent = 'READY · 부저 노드 연결';
    $('alarmStateBadge').textContent = '사용 가능';
    $('alarmStateBadge').className = 'device-state ready';
  } else if (status === 'ALARM_UNAVAILABLE') {
    $('alarmState').textContent = 'ALARM_UNAVAILABLE';
    $('alarmStateBadge').textContent = '확인 필요';
    $('alarmStateBadge').className = 'device-state unavailable';
    if (state.lastAlarmStatus !== 'ALARM_UNAVAILABLE') {
      const risk = state.latestRisk;
      const alarmEvent = {
        id: crypto.randomUUID(), kind: '부저 상태', timestamp: new Date().toISOString(),
        level: risk && Number(risk.level) > 0 ? riskLevel(risk.level).label : '',
        type: risk?.type || '', distance: risk ? Number(risk.distance) : -1,
        point: state.latestPatrol?.current_point || '', robotImagePath: risk?.image_path || '',
        pcImagePath: '', description: '부저 제어 노드를 사용할 수 없습니다.', source: 'ALARM_UNAVAILABLE',
      };
      state.events.unshift(alarmEvent);
      saveEvents();
    }
  } else {
    $('alarmState').textContent = status ? `알 수 없는 상태: ${status}` : '상태 수신 대기';
    $('alarmStateBadge').textContent = '확인 필요';
    $('alarmStateBadge').className = 'device-state unavailable';
  }
  state.lastAlarmStatus = status;
}

function subscribe(topicName, messageType, callback, options = {}) {
  const topic = new ROSLIB.Topic({ ros: state.ros, name: topicName, messageType, ...options });
  topic.subscribe(callback);
  state.topics.push(topic);
  return topic;
}

function connectRos({ automatic = false } = {}) {
  if (state.ros) {
    if (automatic) return;
    state.autoReconnectEnabled = false;
    clearReconnectTimer();
    const ros = state.ros;
    state.disconnecting = true;
    state.ros = null;
    state.topics.forEach((topic) => topic.unsubscribe());
    state.topics = [];
    state.patrolAction = null;
    state.patrolGoalId = null;
    state.cancelRequested = false;
    ros.close();
    setRosConnected(false);
    setConnectionMessage('ROS 연결을 해제했습니다.');
    return;
  }

  if (!automatic) {
    state.autoReconnectEnabled = true;
    clearReconnectTimer();
  }

  const url = $('bridgeUrl').value.trim();
  if (!url.startsWith('ws://') && !url.startsWith('wss://')) {
    setConnectionMessage('주소는 ws:// 또는 wss://로 시작해야 합니다.');
    return;
  }

  const ros = new ROSLIB.Ros({ url });
  state.ros = ros;
  setConnectionMessage(`${url}에 연결을 시도합니다.`);
  ros.on('connection', () => {
    if (state.ros !== ros) return;
    clearReconnectTimer();
    setRosConnected(true);
    setConnectionMessage(state.directoryHandle
      ? '연결 성공. ROS 토픽을 구독하고 있습니다.'
      : '연결 성공. 저장 폴더를 선택해야 위험 기록이 risks.csv에 저장됩니다.');
    state.detectionConnectedAt = Date.now();
    setDetectionState('탐지 메시지 대기', 'waiting');
    setCameraState('카메라 토픽 대기');
    $('alarmState').textContent = '상태 수신 대기';
    $('alarmStateBadge').textContent = '대기';
    $('alarmStateBadge').className = 'device-state';
    state.lastAlarmAt = 0;
    state.patrolAction = new ROSLIB.Action({
      ros,
      name: DEFAULTS.patrolAction,
      actionType: 'safe_rover_interfaces/action/Patrol',
    });
    subscribe(DEFAULTS.riskTopic, 'safe_rover_interfaces/msg/Risk', onRisk);
    subscribe(DEFAULTS.statusTopic, 'safe_rover_interfaces/msg/PatrolStatus', onPatrolStatus);
    subscribe(DEFAULTS.alarmTopic, 'std_msgs/msg/String', onAlarmStatus);
    subscribe(DEFAULTS.detectionTopic, 'safe_rover_interfaces/msg/DetectionArray', onDetections);
    subscribe(DEFAULTS.imageTopic, 'sensor_msgs/msg/CompressedImage', onCompressedImage,
      { throttle_rate: DEFAULTS.captureThrottleMs, queue_length: 1, queue_size: 1 });
    startVideoStream(url);
    renderPatrolControls();
  });
  ros.on('error', (error) => {
    setConnectionMessage(`ROSBridge 연결 오류: ${error?.message || '서버 또는 네트워크를 확인하세요.'}`);
    scheduleReconnect();
  });
  ros.on('close', () => {
    if (state.ros !== ros) {
      state.disconnecting = false;
      return;
    }
    state.ros = null;
    state.topics = [];
    state.patrolAction = null;
    state.patrolGoalId = null;
    state.cancelRequested = false;
    setRosConnected(false);
    if (!state.disconnecting) scheduleReconnect();
    state.disconnecting = false;
  });
}

function detectionColor(className) {
  if (className === 'no_helmet' || className === 'no_vest') return '#ff4d57';
  if (className === 'helmet' || className === 'vest') return '#55d69e';
  if (className === 'person') return '#55c7ff';
  if (className === 'excavator') return '#f4bd55';
  return '#dce7ed';
}

function onDetections(message) {
  state.latestDetections = Array.isArray(message.detections) ? message.detections.slice(0, 100) : [];
  state.lastDetectionAt = Date.now();
  setDetectionState(state.latestDetections.length ? `탐지 ${state.latestDetections.length}개` : '탐지 결과 없음', state.latestDetections.length ? 'active' : 'empty');
  renderDetectionOverlay();
  renderPpeStatus();
}

function renderPpeStatus() {
  const summary = $('ppeStatusSummary');
  const list = $('ppeStatusList');
  if (!summary || !list) return;

  const now = Date.now();
  if (!state.ros) {
    summary.textContent = 'ROS 연결 대기';
    list.innerHTML = '<li class="ppe-status-empty">ROS 연결 후 보호구 판정을 표시합니다.</li>';
    return;
  }

  if (!state.lastDetectionAt) {
    const waitingTooLong = state.detectionConnectedAt && now - state.detectionConnectedAt > 5000;
    summary.textContent = waitingTooLong ? '탐지 메시지 확인 필요' : '판정 메시지 대기';
    list.innerHTML = waitingTooLong
      ? '<li class="ppe-status-empty">/safe_rover/detections 발행 상태를 확인하세요.</li>'
      : '<li class="ppe-status-empty">/safe_rover/detections 수신을 기다리고 있습니다.</li>';
    return;
  }

  if (now - state.lastDetectionAt > 1500) {
    summary.textContent = '탐지 메시지 지연';
    list.innerHTML = '<li class="ppe-status-empty">최근 탐지 메시지가 들어오지 않았습니다.</li>';
    return;
  }

  const persons = state.latestDetections.filter((item) => item?.class_name === 'person');
  if (!persons.length) {
    summary.textContent = '작업자 탐지 없음';
    list.innerHTML = '<li class="ppe-status-empty">현재 프레임에서 작업자가 탐지되지 않았습니다.</li>';
    return;
  }

  const statusLabels = {
    OK: { label: '보호구 착용', className: 'ok' },
    NO_HELMET: { label: '안전모 미착용', className: 'warning' },
    NO_VEST: { label: '안전조끼 미착용', className: 'warning' },
    NO_PPE: { label: '안전모·조끼 미착용', className: 'danger' },
    NEED_CHECK: { label: '판정 확인 필요', className: 'unknown' },
  };

  summary.textContent = `작업자 ${persons.length}명`;
  list.innerHTML = persons.map((person, index) => {
    const code = String(person.ppe_status || '').toUpperCase();
    const status = statusLabels[code] || { label: '판정 데이터 없음', className: 'unknown' };
    return `<li class="ppe-status-row"><span>작업자 ${index + 1}</span><strong class="ppe-status-badge ${status.className}">${status.label}</strong></li>`;
  }).join('');
}
function renderDetectionOverlay() {
  const canvas = $('detectionOverlay');
  const stage = $('videoStage');
  if (!canvas || !stage) return;

  const width = stage.clientWidth;
  const height = stage.clientHeight;
  if (!width || !height) return;

  const pixelRatio = window.devicePixelRatio || 1;
  const pixelWidth = Math.round(width * pixelRatio);
  const pixelHeight = Math.round(height * pixelRatio);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }

  const context = canvas.getContext('2d');
  context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  context.clearRect(0, 0, width, height);

  if (!state.lastDetectionAt || Date.now() - state.lastDetectionAt > 1500 || !state.lastFrameAt || Date.now() - state.lastFrameAt > 6000) return;

  const scale = Math.min(width / 640, height / 360);
  const offsetX = (width - 640 * scale) / 2;
  const offsetY = (height - 360 * scale) / 2;
  context.lineWidth = 2;
  context.font = '12px Arial, sans-serif';
  context.textBaseline = 'top';

  state.latestDetections.forEach((detection) => {
    if (!detection || !detection.class_name) return;
    const xMin = Number(detection.x_min);
    const yMin = Number(detection.y_min);
    const xMax = Number(detection.x_max);
    const yMax = Number(detection.y_max);
    if (![xMin, yMin, xMax, yMax].every(Number.isFinite)) return;

    const left = Math.max(0, Math.min(640, xMin));
    const top = Math.max(0, Math.min(360, yMin));
    const right = Math.max(0, Math.min(640, xMax));
    const bottom = Math.max(0, Math.min(360, yMax));
    if (right <= left || bottom <= top) return;

    const x = offsetX + left * scale;
    const y = offsetY + top * scale;
    const boxWidth = (right - left) * scale;
    const boxHeight = (bottom - top) * scale;
    const color = detectionColor(detection.class_name);
    const confidence = Math.max(0, Math.min(1, Number(detection.confidence) || 0));
    const label = detection.class_name + ' ' + (confidence * 100).toFixed(0) + '%';

    context.strokeStyle = color;
    context.strokeRect(x, y, boxWidth, boxHeight);
    const labelWidth = context.measureText(label).width + 8;
    const labelY = Math.max(0, y - 18);
    context.fillStyle = color;
    context.fillRect(x, labelY, labelWidth, 17);
    context.fillStyle = '#101820';
    context.fillText(label, x + 4, labelY + 2);
  });
}
// web_video_server 스트림 주소: rosbridge 주소(ws://IP:9090)의 IP에 8080 포트
function videoStreamUrl(bridgeUrl) {
  const host = new URL(bridgeUrl.replace(/^ws/, 'http')).hostname;
  return `http://${host}:${DEFAULTS.videoPort}/stream?${DEFAULTS.videoQuery}`;
}

function startVideoStream(bridgeUrl) {
  const image = $('liveImage');
  state.videoStream = true;
  image.onerror = () => {
    // web_video_server가 없거나 끊기면 예전처럼 rosbridge 영상(2초에 1장)으로 표시
    state.videoStream = false;
    $('imageRate').textContent = '스트림 없음 → ROS 영상';
  };
  image.onload = () => {
    $('imageDimensions').textContent = `해상도 ${image.naturalWidth}×${image.naturalHeight}`;
  };
  image.src = videoStreamUrl(bridgeUrl);
  image.hidden = false;
  $('videoPlaceholder').hidden = true;
  $('imageRate').textContent = '영상 스트림';
}

function onCompressedImage(message) {
  const format = String(message.format || '').toLowerCase();
  const mime = format.includes('png') ? 'image/png' : 'image/jpeg';
  const src = `data:${mime};base64,${message.data}`;
  if (!state.videoStream) {
    $('liveImage').src = src;
  }
  $('liveImage').hidden = false;
  $('videoPlaceholder').hidden = true;
  setCameraState('영상 수신 중', true);
  const now = Date.now();
  if (state.lastFrameAt && !state.videoStream) {
    const fps = 1000 / (now - state.lastFrameAt);
    $('imageRate').textContent = `FPS ${fps.toFixed(1)}`;
  }
  state.lastFrameAt = now;
  state.frameCount += 1;
  const stamp = message.header?.stamp;
  const stampSeconds = stamp ? Number(stamp.sec) + Number(stamp.nanosec || 0) / 1e9 : 0;
  state.latestFrames.push({ src, stampSeconds, receivedAt: now });
  renderDetectionOverlay();
  renderPpeStatus();
  if (state.latestFrames.length > 15) state.latestFrames.shift();
  if (state.videoStream) return;
  $('imageDimensions').textContent = '해상도 수신 중';
  $('liveImage').onload = () => {
    $('imageDimensions').textContent = `해상도 ${$('liveImage').naturalWidth}×${$('liveImage').naturalHeight}`;
  };
}

function selectFrame(riskStamp) {
  const recentFrames = state.latestFrames.filter((frame) => Date.now() - frame.receivedAt <= 4000);   // 캡처용 영상 2초 간격
  if (!recentFrames.length) return null;
  const target = riskStamp ? Number(riskStamp.sec) + Number(riskStamp.nanosec || 0) / 1e9 : 0;
  if (!target) return recentFrames[recentFrames.length - 1];
  return recentFrames.reduce((best, frame) => {
    if (!frame.stampSeconds) return best;
    return !best || Math.abs(frame.stampSeconds - target) < Math.abs(best.stampSeconds - target) ? frame : best;
  }, null) || recentFrames[recentFrames.length - 1];
}

async function imageDataToJpeg(dataUrl) {
  const image = new Image();
  image.src = dataUrl;
  await image.decode();
  const canvas = document.createElement('canvas');
  canvas.width = image.naturalWidth;
  canvas.height = image.naturalHeight;
  canvas.getContext('2d').drawImage(image, 0, 0);
  return new Promise((resolve, reject) => canvas.toBlob((blob) => blob ? resolve(blob) : reject(new Error('JPG 변환 실패')), 'image/jpeg', 0.92));
}

async function saveRiskCapture(event, riskStamp) {
  if (!state.directoryHandle) {
    updateEvent(event.id, { pcImagePath: '저장 폴더 미선택' });
    return;
  }
  const frame = selectFrame(riskStamp);
  if (!frame) {
    updateEvent(event.id, { pcImagePath: '카메라 프레임 없음' });
    return;
  }
  const jpeg = await imageDataToJpeg(frame.src);
  const filename = `safe_rover_${event.timestamp.replace(/[-:.TZ]/g, '').slice(0, 14)}_${event.id.slice(0, 8)}.jpg`;
  const fileHandle = await state.directoryHandle.getFileHandle(filename, { create: true });
  const writable = await fileHandle.createWritable();
  await writable.write(jpeg);
  await writable.close();
  updateEvent(event.id, { pcImagePath: `${state.directoryHandle.name}/${filename}` });
}

function updateEvent(id, changes) {
  const event = state.events.find((item) => item.id === id);
  if (event) Object.assign(event, changes);
  saveEvents();
}

function addSampleRisk(level) {
  const samples = {
    0: { type: 'NEED_CHECK', distance: -1, description: '보호구 확인 필요 (가려짐·화면 밖)' },
    1: { type: 'PROXIMITY', distance: 1.25, description: '작업자와 중장비가 주의 거리 안에 있습니다.' },
    2: { type: 'PROXIMITY', distance: 0.42, description: '작업자와 중장비 거리 0.42m 접근.' },
  };
  const message = {
    header: { stamp: { sec: Math.floor(Date.now() / 1000), nanosec: 0 } },
    level,
    image_path: '',
    ...samples[level],
  };
  onRisk(message, { sample: true });
  $('connectionMessage').textContent = '샘플 기록입니다. 실제 ROS 데이터는 수신하지 않았습니다.';
}

function renderEvents() {
  const rows = $('eventRows');
  renderFolderState();
  $('recordCount').textContent = `${state.events.length}건`;
  $('exportButton').disabled = state.events.length === 0;
  if (!state.events.length) {
    rows.innerHTML = '<tr class="empty-row"><td colspan="9"><span class="empty-icon">≡</span><strong>저장된 위험 기록이 없습니다</strong><small>Risk 메시지를 받으면 여기에 기록됩니다</small></td></tr>';
    return;
  }
  rows.innerHTML = state.events.map((event) => {
    const time = displayTime(new Date(event.timestamp));
    const badgeClass = event.level === '위험' ? 'danger' : event.level === '주의' ? 'caution' : '';
    const capture = event.pcImagePath || event.robotImagePath || '없음';
    return `<tr><td>${escapeHtml(event.kind || '위험')}</td><td>${escapeHtml(time)}</td><td><span class="level-tag ${badgeClass}">${escapeHtml(event.level || '--')}</span></td><td>${escapeHtml(event.type || '--')}</td><td>${Number(event.distance) >= 0 ? `${Number(event.distance).toFixed(2)} m` : '--'}</td><td>${escapeHtml(event.point || '--')}</td><td title="${escapeHtml(event.description || '')}">${escapeHtml(shorten(event.description || '--', 36))}</td><td title="${escapeHtml(capture)}">${escapeHtml(shorten(capture, 24))}</td><td>${escapeHtml(event.source || '--')}</td></tr>`;
  }).join('');
}

function escapeHtml(value) {
  return String(value).replace(/[&<>"']/g, (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[char]);
}

function shorten(value, maxLength) {
  return value.length > maxLength ? `${value.slice(0, maxLength - 1)}…` : value;
}

// CSV 시각은 PC 현지 시각(한국 시간)으로: 2026-12-08 15:22:08
function csvTime(iso) {
  const date = new Date(iso);
  if (Number.isNaN(date.getTime())) return iso || '';
  const pad = (value) => String(value).padStart(2, '0');
  return `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())} `
    + `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
}

function csvCell(value) {
  return '"' + String(value ?? '').replaceAll('"', '""') + '"';
}

function appendRiskCsv(event) {
  if (!state.directoryHandle) {
    return Promise.reject(new Error('먼저 저장 폴더를 선택하세요.'));
  }

  const header = [
    '발생시각', '위험등급', '유형', '거리(m)', '순찰지점',
    '로봇캡처경로', 'PC캡처경로', '설명', '출처',
  ].map(csvCell).join(',');

  const row = [
    csvTime(event.timestamp),
    event.level,
    event.type,
    Number(event.distance) >= 0 ? Number(event.distance).toFixed(2) : '',
    event.point,
    event.robotImagePath,
    event.pcImagePath,
    event.description,
    event.source,
  ].map(csvCell).join(',');

  const writeRow = async () => {
    const fileHandle = await state.directoryHandle.getFileHandle('risks.csv', { create: true });
    const existingFile = await fileHandle.getFile();
    const writable = await fileHandle.createWritable({ keepExistingData: true });

    await writable.seek(existingFile.size);

    if (existingFile.size === 0) {
      await writable.write('\uFEFF' + header + '\r\n');
    }

    await writable.write(row + '\r\n');
    await writable.close();
  };

  state.csvWriteQueue = state.csvWriteQueue.then(writeRow, writeRow);
  return state.csvWriteQueue;
}
function exportCsv() {
  const header = ['구분', '발생시각', '위험등급', '유형', '거리(m)', '순찰지점', '로봇캡처경로', 'PC캡처경로', '설명', '출처'];
  const lines = [header, ...state.events.map((event) => [
    event.kind, csvTime(event.timestamp), event.level, event.type,
    Number(event.distance) >= 0 ? Number(event.distance).toFixed(2) : '',
    event.point, event.robotImagePath, event.pcImagePath, event.description, event.source,
  ])].map((row) => row.map((value) => `"${String(value ?? '').replaceAll('"', '""')}"`).join(','));
  const blob = new Blob(['\uFEFF', lines.join('\r\n')], { type: 'text/csv;charset=utf-8' });
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = `safe_rover_events_${csvTime(new Date().toISOString()).slice(0, 10)}.csv`;
  link.click();
  URL.revokeObjectURL(link.href);
}

async function chooseSaveFolder() {
  if (!window.showDirectoryPicker) {
    setConnectionMessage('이 Chrome 환경은 폴더 선택 저장을 지원하지 않습니다. 최신 Chrome을 사용하세요.');
    return;
  }
  try {
    state.directoryHandle = await window.showDirectoryPicker({ mode: 'readwrite' });
    renderFolderState();
    const written = await flushPendingCsv();
    setConnectionMessage(written
      ? `밀린 기록 ${written}건을 risks.csv에 저장했습니다. 앞으로 위험 기록과 캡처를 이 폴더에 저장합니다.`
      : '위험 기록은 risks.csv에, 위험 순간 캡처는 JPG로 이 폴더에 저장합니다.');
  } catch (error) {
    if (error.name !== 'AbortError') setConnectionMessage(`폴더 선택 실패: ${error.message}`);
  }
}

function init() {
  window.addEventListener('resize', renderDetectionOverlay);
  $('bridgeUrl').value = localStorage.getItem('safe-rover-bridge-url') || DEFAULTS.bridgeUrl;
  $('connectButton').addEventListener('click', () => connectRos());
  $('startPatrolButton').addEventListener('click', () => startPatrol(false));   // 클릭 이벤트가 resume 자리로 들어가지 않게
  $('pausePatrolButton').addEventListener('click', pausePatrol);
  $('resumePatrolButton').addEventListener('click', resumePatrol);
  $('homeButton').addEventListener('click', () => startPatrol(false, true));
  $('bridgeUrl').addEventListener('change', () => localStorage.setItem('safe-rover-bridge-url', $('bridgeUrl').value.trim()));
  $('chooseFolderButton').addEventListener('click', chooseSaveFolder);
  $('exportButton').addEventListener('click', exportCsv);
  $('sampleCautionButton').addEventListener('click', () => addSampleRisk(1));
  $('sampleDangerButton').addEventListener('click', () => addSampleRisk(2));
  $('sampleCheckButton').addEventListener('click', () => addSampleRisk(0));
  $('fullscreenButton').addEventListener('click', async () => {
    const stage = $('videoStage');
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await stage.requestFullscreen();
    } catch (error) {
      setConnectionMessage(`전체 화면을 열지 못했습니다: ${error.message}`);
    }
  });
  document.addEventListener('fullscreenchange', () => {
    $('fullscreenButton').setAttribute('aria-label', document.fullscreenElement ? '전체 화면 종료' : '전체 화면');
    renderDetectionOverlay();
  renderPpeStatus();
  });
  $('overviewNav').addEventListener('click', () => $('cameraPanel').scrollIntoView({ behavior: 'smooth', block: 'start' }));
  $('eventsNav').addEventListener('click', () => $('eventsPanel').scrollIntoView({ behavior: 'smooth', block: 'start' }));
  renderPatrolControls();
  window.setInterval(() => {
    const now = Date.now();
    if (state.lastDetectionAt && now - state.lastDetectionAt > 1500) {
      state.latestDetections = [];
      state.lastDetectionAt = 0;
      renderDetectionOverlay();
  renderPpeStatus();
      if (state.ros) setDetectionState('탐지 메시지 지연', 'stale');
    } else if (state.ros && state.detectionConnectedAt && !state.lastDetectionAt && now - state.detectionConnectedAt > 5000) {
      setDetectionState('탐지 토픽 확인 필요', 'stale');
    }
    if (state.lastPatrolAt && now - state.lastPatrolAt > 3000) {
      $('patrolState').innerHTML = '<i class="state-dot idle"></i>상태 지연';
      $('controlStatusText').textContent = '현재 상태: 상태 지연';
      renderPatrolControls();
    }
    if (state.lastFrameAt && now - state.lastFrameAt > 6000) {   // 캡처용 ROS 영상이 2초 간격이라 6초
      state.lastFrameAt = 0;
      state.latestFrames = [];
      $('liveImage').hidden = true;
      $('videoPlaceholder').hidden = false;
      $('videoPlaceholder').querySelector('strong').textContent = '영상 수신 끊김';
      $('videoPlaceholder').querySelector('p').textContent = '카메라 토픽과 ROS 연결을 확인하세요';
      $('imageDimensions').textContent = '해상도 --';
      $('imageRate').textContent = 'FPS --';
      setCameraState('영상 수신 끊김');
      renderDetectionOverlay();
  renderPpeStatus();
    }
    if (state.lastAlarmAt && now - state.lastAlarmAt > 3000) {
      $('alarmState').textContent = '상태 수신 끊김';
      $('alarmStateBadge').textContent = '연결 확인';
      $('alarmStateBadge').className = 'device-state unavailable';
    }
  }, 1000);
  resetLiveData();
  renderEvents();
}

init();
