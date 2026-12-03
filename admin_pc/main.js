import * as ROSLIB from 'roslib';

const DEFAULTS = {
  bridgeUrl: 'ws://192.168.0.9:9090',
  riskTopic: '/safe_rover/risk',
  statusTopic: '/safe_rover/status',
  alarmTopic: '/safe_rover/alarm_status',
  detectionTopic: '/safe_rover/detections',
  imageTopic: '/depth_cam/rgb/image_raw/compressed',
  patrolAction: '/safe_rover/patrol',
  resumeService: '/safe_rover/resume',
};
const PATROL_STATE = { IDLE: 0, PATROLLING: 1, PAUSED: 2, DONE: 3, ERROR: 4 };
const STORAGE_KEY = 'safe-rover-admin-events-v1';
const $ = (id) => document.getElementById(id);

const state = {
  ros: null,
  topics: [],
  patrolActionClient: null,
  resumeService: null,
  patrolGoal: null,
  cancelRequested: false,
  disconnecting: false,
  latestPatrol: null,
  latestRisk: null,
  latestFrames: [],
  latestDetections: [],
  lastDetectionAt: 0,
  lastFrameAt: 0,
  lastPatrolAt: 0,
  lastAlarmAt: 0,
  alarmStatus: null,
  lastAlarmStatus: null,
  directoryHandle: null,
  events: loadEvents(),
  lastLoggedRisk: null,
  lastLoggedAt: 0,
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

function setRosConnected(connected) {
  $('robotConnection').textContent = connected ? '연결됨' : '연결 끊김';
  $('connectionBadge').classList.toggle('connected', connected);
  $('connectionBadge').innerHTML = `<span class="pill-dot"></span>${connected ? 'ROS 연결됨' : 'ROS 연결 전'}`;
  $('connectButton').textContent = connected ? '연결 해제' : 'ROS 연결';
  renderPatrolControls();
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
  const names = ['대기', '순찰 중', '일시 정지', '완료', '오류'];
  const name = names[Number(message.state)] || `알 수 없음 (${message.state})`;
  $('patrolState').innerHTML = `<i class="state-dot ${Number(message.state) === 1 ? 'active' : Number(message.state) === 4 ? 'danger-dot' : 'idle'}"></i>${name}`;
  $('currentPoint').textContent = message.current_point || '--';
  $('controlStatusText').textContent = `현재 상태: ${name}`;
  $('lastStatusTime').textContent = displayTime(new Date());
  renderPatrolControls();
}

function renderPatrolControls() {
  const connected = Boolean(state.ros && state.patrolActionClient && state.resumeService);
  const patrolState = state.latestPatrol ? Number(state.latestPatrol.state) : PATROL_STATE.IDLE;
  const goalActive = Boolean(state.patrolGoal);
  $('startPatrolButton').disabled = !connected || goalActive || ![PATROL_STATE.IDLE, PATROL_STATE.DONE, PATROL_STATE.ERROR].includes(patrolState);
  $('pausePatrolButton').disabled = !connected || state.cancelRequested || (patrolState !== PATROL_STATE.PATROLLING && !goalActive);
  $('resumePatrolButton').disabled = !connected || patrolState !== PATROL_STATE.PAUSED;
  $('controlLock').textContent = connected ? 'ROS 제어 연결됨' : 'ROS 연결 필요';
  $('controlCommandStatus').textContent = connected ? 'F-06 제어 인터페이스 연결' : '제어 명령 대기';
}

function startPatrol() {
  if (!state.patrolActionClient || $('startPatrolButton').disabled) return;
  const goal = new ROSLIB.Goal({
    actionClient: state.patrolActionClient,
    goalMessage: { points: [], laps: 0 },
  });
  state.patrolGoal = goal;
  state.cancelRequested = false;
  goal.on('feedback', (feedback) => {
    if (feedback.current_point) $('currentPoint').textContent = feedback.current_point;
  });
  goal.on('result', (result) => {
    if (state.patrolGoal === goal) state.patrolGoal = null;
    const wasCanceled = state.cancelRequested || Number(state.latestPatrol?.state) === PATROL_STATE.PAUSED;
    state.cancelRequested = false;
    const message = wasCanceled
      ? '순찰 액션을 취소했습니다. 재개 버튼으로 이어서 진행할 수 있습니다.'
      : result.success
      ? `순찰 액션 완료 (${result.completed_laps ?? 0}회)`
      : `순찰 액션 실패: ${result.reason || '원인 미상'}`;
    setConnectionMessage(message);
    renderPatrolControls();
  });
  goal.on('status', (status) => {
    if ([4, 5, 8].includes(Number(status?.status))) {
      if (state.patrolGoal === goal) state.patrolGoal = null;
      renderPatrolControls();
    }
  });
  try {
    goal.send();
    setConnectionMessage('순찰 시작 명령을 보냈습니다. 로봇 상태 토픽을 확인하세요.');
  } catch (error) {
    state.patrolGoal = null;
    setConnectionMessage(`순찰 시작 명령 실패: ${error.message}`);
  }
  renderPatrolControls();
}

function pausePatrol() {
  if (!state.patrolActionClient || $('pausePatrolButton').disabled) return;
  try {
    if (state.patrolGoal) state.patrolGoal.cancel();
    else state.patrolActionClient.cancel();
    state.cancelRequested = true;
    setConnectionMessage('순찰 액션 취소 명령을 보냈습니다. 상태 토픽에서 일시 정지를 확인하세요.');
    renderPatrolControls();
  } catch (error) {
    setConnectionMessage(`순찰 취소 명령 실패: ${error.message}`);
  }
}

function resumePatrol() {
  if (!state.resumeService || $('resumePatrolButton').disabled) return;
  try {
    state.resumeService.callService(new ROSLIB.ServiceRequest({}), (response) => {
      setConnectionMessage(response.success
        ? `재개 요청 성공${response.message ? `: ${response.message}` : ''}`
        : `재개 요청 실패${response.message ? `: ${response.message}` : ''}`);
    }, (error) => {
      setConnectionMessage(`재개 서비스 호출 실패: ${error?.message || '서비스 응답을 받지 못했습니다.'}`);
    });
  } catch (error) {
    setConnectionMessage(`재개 서비스 호출 실패: ${error.message}`);
  }
}

function onRisk(message, { sample = false } = {}) {
  const level = riskLevel(message.level);
  const receivedAt = stampToDate(message.header?.stamp);
  const previousRisk = state.latestRisk;
  state.latestRisk = message;
  if (Number(message.level) === 0) {
    $('riskSummary').className = 'risk-summary neutral';
    $('riskLevelText').textContent = '정상';
    $('riskDescription').textContent = '현재 위험 메시지가 없습니다';
    $('riskLevelCode').textContent = 'NORMAL';
    $('riskReceiveBadge').innerHTML = '<span></span>정상 수신';
    $('riskType').textContent = '--';
    $('riskDistance').textContent = '-- m';
    $('riskTime').textContent = displayTime(receivedAt);
    $('riskPoint').textContent = state.latestPatrol?.current_point || '--';
    return;
  }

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

  const key = `${sample ? 'sample|' : ''}${message.level}|${message.type}|${message.description}|${state.latestPatrol?.current_point || ''}`;
  const now = Date.now();
  if (key === state.lastLoggedRisk && now - state.lastLoggedAt < 2000) return;
  state.lastLoggedRisk = key;
  state.lastLoggedAt = now;
  const event = {
    id: crypto.randomUUID(), kind: '위험', timestamp: receivedAt.toISOString(), level: level.label,
    type: message.type || '', distance: Number(message.distance),
    point: state.latestPatrol?.current_point || '',
    robotImagePath: message.image_path || '', pcImagePath: '', description: message.description || '',
    source: sample ? '샘플' : 'ROS 2',
  };
  state.events.unshift(event);
  saveEvents();
  if (!sample) {
    saveRiskCapture(event, message.header?.stamp).catch((error) => {
      console.warn('위험 순간 캡처를 저장하지 못했습니다.', error);
      updateEvent(event.id, { pcImagePath: '저장 실패' });
    });
  }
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

function connectRos() {
  if (state.ros) {
    const ros = state.ros;
    state.disconnecting = true;
    state.ros = null;
    state.topics.forEach((topic) => topic.unsubscribe());
    state.topics = [];
    state.patrolActionClient = null;
    state.resumeService = null;
    state.patrolGoal = null;
    state.cancelRequested = false;
    ros.close();
    setRosConnected(false);
    setConnectionMessage('ROS 연결을 해제했습니다.');
    return;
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
    setRosConnected(true);
    setConnectionMessage('연결 성공. ROS 토픽을 구독하고 있습니다.');
    state.patrolActionClient = new ROSLIB.ActionClient({
      ros,
      serverName: DEFAULTS.patrolAction,
      actionName: 'safe_rover_interfaces/action/Patrol',
    });
    state.resumeService = new ROSLIB.Service({
      ros,
      name: DEFAULTS.resumeService,
      serviceType: 'std_srvs/srv/Trigger',
    });
    subscribe(DEFAULTS.riskTopic, 'safe_rover_interfaces/msg/Risk', onRisk);
    subscribe(DEFAULTS.statusTopic, 'safe_rover_interfaces/msg/PatrolStatus', onPatrolStatus);
    subscribe(DEFAULTS.alarmTopic, 'std_msgs/msg/String', onAlarmStatus);
    subscribe(DEFAULTS.detectionTopic, 'safe_rover_interfaces/msg/DetectionArray', onDetections);
    subscribe(DEFAULTS.imageTopic, 'sensor_msgs/msg/CompressedImage', onCompressedImage,
      { throttle_rate: 100, queue_length: 1, queue_size: 1 });
    renderPatrolControls();
  });
  ros.on('error', (error) => {
    setConnectionMessage(`ROSBridge 연결 오류: ${error?.message || '서버 또는 네트워크를 확인하세요.'}`);
  });
  ros.on('close', () => {
    if (state.ros !== ros) {
      state.disconnecting = false;
      return;
    }
    state.ros = null;
    state.topics = [];
    state.patrolActionClient = null;
    state.resumeService = null;
    state.patrolGoal = null;
    state.cancelRequested = false;
    setRosConnected(false);
    if (!state.disconnecting) setConnectionMessage('ROSBridge 연결이 끊겼습니다. 서버와 네트워크를 확인하세요.');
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
  renderDetectionOverlay();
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

  if (!state.lastDetectionAt || Date.now() - state.lastDetectionAt > 1500) return;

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
function onCompressedImage(message) {
  const format = String(message.format || '').toLowerCase();
  const mime = format.includes('png') ? 'image/png' : 'image/jpeg';
  const src = `data:${mime};base64,${message.data}`;
  $('liveImage').src = src;
  $('liveImage').hidden = false;
  $('videoPlaceholder').hidden = true;
  $('cameraState').innerHTML = '<span class="tiny-green connected-dot"></span>영상 수신 중';
  const now = Date.now();
  if (state.lastFrameAt) {
    const fps = 1000 / (now - state.lastFrameAt);
    $('imageRate').textContent = `FPS ${fps.toFixed(1)}`;
  }
  state.lastFrameAt = now;
  state.frameCount += 1;
  const stamp = message.header?.stamp;
  const stampSeconds = stamp ? Number(stamp.sec) + Number(stamp.nanosec || 0) / 1e9 : 0;
  state.latestFrames.push({ src, stampSeconds, receivedAt: now });
  renderDetectionOverlay();
  if (state.latestFrames.length > 15) state.latestFrames.shift();
  $('imageDimensions').textContent = '해상도 수신 중';
  $('liveImage').onload = () => {
    $('imageDimensions').textContent = `해상도 ${$('liveImage').naturalWidth}×${$('liveImage').naturalHeight}`;
  };
}

function selectFrame(riskStamp) {
  const recentFrames = state.latestFrames.filter((frame) => Date.now() - frame.receivedAt <= 2000);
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
  const point = state.latestPatrol?.current_point || 'P1';
  const message = {
    header: { stamp: { sec: Math.floor(Date.now() / 1000), nanosec: 0 } },
    level,
    type: 'PROXIMITY',
    distance: level === 2 ? 0.42 : 1.25,
    image_path: '',
    description: level === 2 ? '작업자와 중장비 거리 0.42m 접근.' : '작업자와 중장비가 주의 거리 안에 있습니다.',
  };
  onRisk(message, { sample: true });
  $('connectionMessage').textContent = '샘플 기록입니다. 실제 ROS 데이터는 수신하지 않았습니다.';
}

function renderEvents() {
  const rows = $('eventRows');
  $('recordCount').textContent = `${state.events.length}건`;
  $('exportButton').disabled = state.events.length === 0;
  if (!state.events.length) {
    rows.innerHTML = '<tr class="empty-row"><td colspan="7"><span class="empty-icon">≡</span><strong>저장된 위험 기록이 없습니다</strong><small>Risk 메시지를 받으면 여기에 기록됩니다</small></td></tr>';
    return;
  }
  rows.innerHTML = state.events.slice(0, 30).map((event) => {
    const time = displayTime(new Date(event.timestamp));
    const badgeClass = event.level === '위험' ? 'danger' : event.level === '주의' ? 'caution' : '';
    const capture = event.pcImagePath || event.robotImagePath || '없음';
    return `<tr><td>${escapeHtml(event.kind || '위험')}</td><td>${escapeHtml(time)}</td><td><span class="level-tag ${badgeClass}">${escapeHtml(event.level || '--')}</span></td><td>${escapeHtml(event.type || event.source || '--')}</td><td>${Number(event.distance) >= 0 ? `${Number(event.distance).toFixed(2)} m` : '--'}</td><td>${escapeHtml(event.point || '--')}</td><td title="${escapeHtml(capture)}">${escapeHtml(shorten(capture, 24))}</td></tr>`;
  }).join('');
}

function escapeHtml(value) {
  return String(value).replace(/[&<>"']/g, (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[char]);
}

function shorten(value, maxLength) {
  return value.length > maxLength ? `${value.slice(0, maxLength - 1)}…` : value;
}

function exportCsv() {
  const header = ['구분', '발생시각', '위험등급', '유형', '거리(m)', '순찰지점', '로봇캡처경로', 'PC캡처경로', '설명', '출처'];
  const lines = [header, ...state.events.map((event) => [
    event.kind, event.timestamp, event.level, event.type,
    Number(event.distance) >= 0 ? Number(event.distance).toFixed(2) : '',
    event.point, event.robotImagePath, event.pcImagePath, event.description, event.source,
  ])].map((row) => row.map((value) => `"${String(value ?? '').replaceAll('"', '""')}"`).join(','));
  const blob = new Blob(['\uFEFF', lines.join('\r\n')], { type: 'text/csv;charset=utf-8' });
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = `safe_rover_events_${new Date().toISOString().slice(0, 10)}.csv`;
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
    $('folderState').textContent = `${state.directoryHandle.name} 선택됨`;
    setConnectionMessage('위험 이벤트의 최근 영상 프레임을 JPG로 선택 폴더에 저장합니다.');
  } catch (error) {
    if (error.name !== 'AbortError') setConnectionMessage(`폴더 선택 실패: ${error.message}`);
  }
}

function init() {
  window.addEventListener('resize', renderDetectionOverlay);
  $('bridgeUrl').value = localStorage.getItem('safe-rover-bridge-url') || DEFAULTS.bridgeUrl;
  $('connectButton').addEventListener('click', connectRos);
  $('startPatrolButton').addEventListener('click', startPatrol);
  $('pausePatrolButton').addEventListener('click', pausePatrol);
  $('resumePatrolButton').addEventListener('click', resumePatrol);
  $('bridgeUrl').addEventListener('change', () => localStorage.setItem('safe-rover-bridge-url', $('bridgeUrl').value.trim()));
  $('chooseFolderButton').addEventListener('click', chooseSaveFolder);
  $('exportButton').addEventListener('click', exportCsv);
  $('sampleCautionButton').addEventListener('click', () => addSampleRisk(1));
  $('sampleDangerButton').addEventListener('click', () => addSampleRisk(2));
  renderPatrolControls();
  window.setInterval(() => {
    const now = Date.now();
    if (state.lastDetectionAt && now - state.lastDetectionAt > 1500) {
      state.latestDetections = [];
      state.lastDetectionAt = 0;
      renderDetectionOverlay();
    }
    if (state.lastPatrolAt && now - state.lastPatrolAt > 3000) {
      $('patrolState').innerHTML = '<i class="state-dot idle"></i>상태 지연';
    }
    if (state.lastAlarmAt && now - state.lastAlarmAt > 3000) {
      $('alarmState').textContent = '상태 수신 끊김';
      $('alarmStateBadge').textContent = '연결 확인';
      $('alarmStateBadge').className = 'device-state unavailable';
    }
  }, 1000);
  renderEvents();
}

init();
