/* Unitree H2 3D Status & Command Console — Responsive Offline Frontend */
(() => {
  'use strict';

  const TEMP_MIN = 20;
  const TEMP_MAX = 100;
  const H2_STAND_Y = 1.04;
  const JOY_DEADZONE = 0.12;
  const JOY_EXPO = 1.4;

  // ------------------------------------------------------------------ Viewport & Mobile Layout
  const hdrEl = document.getElementById('mainHeader');
  const rootEl = document.documentElement;
  const updateHdrH = () => {
    if (hdrEl) rootEl.style.setProperty('--hdr-h', `${hdrEl.offsetHeight}px`);
  };
  const vv = window.visualViewport;
  const updateVVH = () => {
    rootEl.style.setProperty('--vvh', `${vv ? vv.height : window.innerHeight}px`);
  };
  if ('ResizeObserver' in window && hdrEl) {
    new ResizeObserver(updateHdrH).observe(hdrEl);
  }
  updateHdrH();
  updateVVH();
  if (vv) {
    vv.addEventListener('resize', updateVVH);
    vv.addEventListener('scroll', updateVVH);
  } else {
    window.addEventListener('resize', updateVVH);
  }
  window.addEventListener('orientationchange', () => setTimeout(() => { updateHdrH(); updateVVH(); }, 280));

  // ------------------------------------------------------------------ App State
  let catalog = null;
  let runtimeCfg = { socketio_enabled: false, transport: 'sim', limits: { max_vx: 0.8, max_vy: 0.4, max_omega: 0.8 } };
  let socket = null;
  let sseSource = null;

  let latestPayload = null;
  let motorMapping = { motor_names: {}, motor_to_mesh: {}, motor_groups: [] };
  let motorMapById = {};
  let selectedMotorId = null;
  let selectedMesh = null;
  let hoveredMesh = null;
  let activeGroupFilter = 'all';
  let activeLogFilter = 'all';
  let activeTab = 'control';
  let colorMode = 'real';
  let showPositions = true;
  let followPelvisTilt = true;
  let wireframeMode = false;
  let alertMutedFor = '';
  let armSdkEnabled = false;
  let handSide = 'both';
  let handAutoSend = true;
  let handSliderDebounce = null;
  let topicsTimer = null;
  let cameraOpen = false;
  let cameraPaused = false;
  let remoteOpen = false;

  // Two-tap confirm arming state (key -> timeoutId)
  const armedButtons = new Map();

  // ------------------------------------------------------------------ Helpers
  function escapeHtml(s) {
    return String(s ?? '')
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  async function apiPost(url, body = {}) {
    try {
      const resp = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      const data = await resp.json().catch(() => ({ ok: false, error: `HTTP ${resp.status}` }));
      return data;
    } catch (err) {
      return { ok: false, error: err.message || 'Network error' };
    }
  }

  function shapeStick(x) {
    const ax = Math.abs(x);
    if (ax <= JOY_DEADZONE) return 0;
    const scaled = Math.min(1, (ax - JOY_DEADZONE) / (1 - JOY_DEADZONE));
    return Math.sign(x) * Math.pow(scaled, JOY_EXPO);
  }

  function withConfirm(btn, labelText, onConfirm) {
    if (armedButtons.has(btn)) {
      clearTimeout(armedButtons.get(btn));
      armedButtons.delete(btn);
      btn.removeAttribute('data-armed');
      if (btn.dataset.origHtml) btn.innerHTML = btn.dataset.origHtml;
      onConfirm();
      return;
    }
    btn.dataset.origHtml = btn.innerHTML;
    btn.setAttribute('data-armed', 'true');
    btn.innerHTML = `<span>Confirm ${escapeHtml(labelText)}?</span><small>Tap again within 3 s</small>`;
    if (navigator.vibrate) navigator.vibrate(25);
    const tid = setTimeout(() => {
      armedButtons.delete(btn);
      btn.removeAttribute('data-armed');
      if (btn.dataset.origHtml) btn.innerHTML = btn.dataset.origHtml;
    }, 3000);
    armedButtons.set(btn, tid);
  }

  // ------------------------------------------------------------------ Three.js 31-DoF H2 Scene
  let scene, camera, renderer, controls, robotRoot, robotTiltWrapper, robotTiltGroup;
  let sceneGrid = null, sceneFloor = null;
  let initialCameraFocused = false, userMovedCamera = false, chaseCamera = false;
  const _chaseTarget = new THREE.Vector3();
  const _chasePos = new THREE.Vector3();
  const _footBox = new THREE.Box3();
  const _tmpBox = new THREE.Box3();
  const FOOT_LINKS = ['left_ankle_pitch_link', 'right_ankle_pitch_link', 'left_ankle_roll_link', 'right_ankle_roll_link'];
  const linkObjects = {};
  const linkMeshes = {};
  const jointData = {};
  const motorToJoint = {};
  const raycaster = new THREE.Raycaster();
  const pointerNdc = new THREE.Vector2();

  function getTempColor(temp) {
    const norm = Math.max(0, Math.min(1, (temp - TEMP_MIN) / (TEMP_MAX - TEMP_MIN)));
    const stops = [
      [0.0, 0x3b82f6],
      [0.25, 0x06b6d4],
      [0.5, 0x22c55e],
      [0.75, 0xf59e0b],
      [1.0, 0xef4444],
    ];
    for (let i = 0; i < stops.length - 1; i++) {
      const [p0, c0] = stops[i];
      const [p1, c1] = stops[i + 1];
      if (norm <= p1) {
        const t = (norm - p0) / (p1 - p0);
        return new THREE.Color(c0).lerp(new THREE.Color(c1), t);
      }
    }
    return new THREE.Color(0xef4444);
  }

  function getMotorTemp(m) {
    if (!m) return TEMP_MIN;
    if (colorMode === 'surface') return Number(m.surface ?? m.avg ?? TEMP_MIN);
    if (colorMode === 'winding') return Number(m.winding ?? m.avg ?? TEMP_MIN);
    return Number(m.avg ?? TEMP_MIN);
  }

  function getMotorVisualColor(m) {
    if (!m) return new THREE.Color(0x64748b);
    if (colorMode === 'fault') {
      return (m.motorstate && m.motorstate !== 0) ? new THREE.Color(0xef4444) : new THREE.Color(0x22c55e);
    }
    return getTempColor(getMotorTemp(m));
  }

  function getRealRobotStyle(linkName, materialName) {
    if (materialName === 'dark') {
      return { color: 0x1c2026, specular: 0x3b4452, shininess: 28 };
    }
    if (materialName === 'face_pearl' || linkName === 'head_yaw_link') {
      return { color: 0xd6dbe2, specular: 0x64748b, shininess: 48 };
    }
    return { color: 0x9ca4af, specular: 0x94a3b8, shininess: 68 };
  }

  function applySceneTheme(theme) {
    if (!scene) return;
    if (sceneGrid) {
      scene.remove(sceneGrid);
      if (sceneGrid.geometry) sceneGrid.geometry.dispose();
      if (sceneGrid.material) sceneGrid.material.dispose();
    }
    if (sceneFloor) {
      scene.remove(sceneFloor);
      if (sceneFloor.geometry) sceneFloor.geometry.dispose();
      if (sceneFloor.material) sceneFloor.material.dispose();
    }
    const isDark = theme === 'dark';
    const floorGeo = new THREE.CircleGeometry(14, 64);
    floorGeo.rotateX(-Math.PI / 2);
    const floorMat = new THREE.MeshPhongMaterial({
      color: isDark ? 0x0b1324 : 0x64748b,
      specular: isDark ? 0x0f172a : 0x1e293b,
      shininess: isDark ? 12 : 22,
    });
    sceneFloor = new THREE.Mesh(floorGeo, floorMat);
    sceneFloor.position.y = -0.002;
    scene.add(sceneFloor);

    sceneGrid = new THREE.GridHelper(
      16,
      32,
      isDark ? 0x38bdf8 : 0x334155,
      isDark ? 0x1e293b : 0x475569
    );
    sceneGrid.position.y = 0.001;
    sceneGrid.material.transparent = true;
    sceneGrid.material.opacity = isDark ? 0.45 : 0.55;
    scene.add(sceneGrid);
  }

  function applyTheme(theme) {
    const resolved = theme === 'dark' ? 'dark' : 'light';
    if (resolved === 'dark') {
      document.documentElement.dataset.theme = 'dark';
    } else {
      delete document.documentElement.dataset.theme;
    }
    const lbl = document.getElementById('themeToggleLbl');
    if (lbl) lbl.textContent = resolved === 'dark' ? 'Dark' : 'Bright';
    const btn = document.getElementById('themeToggleBtn');
    if (btn) btn.title = resolved === 'dark' ? 'Switch to Bright Studio Theme' : 'Switch to Dark Console Theme';
    try { localStorage.setItem('h2_theme', resolved); } catch (_) {}
    applySceneTheme(resolved);
  }

  function applyMeshMaterial(mesh, state) {
    if (!mesh || !mesh.material) return;
    const m = mesh.userData.motorData;
    const realStyle = getRealRobotStyle(mesh.userData.linkName, mesh.userData.materialName);
    mesh.material.specular.setHex(realStyle.specular);
    mesh.material.shininess = realStyle.shininess;

    let base;
    let emissiveColor;
    let baseEmissive;

    if (!m || colorMode === 'real') {
      base = new THREE.Color(realStyle.color);
      emissiveColor = new THREE.Color(0x000000);
      baseEmissive = 0.0;
      if (m && colorMode === 'real') {
        const tempVal = getMotorTemp(m);
        if (m.motorstate && m.motorstate !== 0) {
          base.lerp(new THREE.Color(0xef4444), 0.55);
          emissiveColor.setHex(0xef4444);
          baseEmissive = 0.35;
        } else if (tempVal >= 80) {
          base.lerp(new THREE.Color(0xef4444), 0.50);
          emissiveColor.setHex(0xef4444);
          baseEmissive = 0.30;
        } else if (tempVal >= 65) {
          base.lerp(new THREE.Color(0xf59e0b), 0.38);
          emissiveColor.setHex(0xf59e0b);
          baseEmissive = 0.22;
        }
      }
    } else {
      base = getMotorVisualColor(m);
      emissiveColor = base.clone();
      const tempVal = getMotorTemp(m);
      baseEmissive = colorMode === 'fault'
        ? ((m && m.motorstate) ? 0.45 : 0.08)
        : (tempVal >= 65 ? 0.35 : 0.14);
    }

    if (state === 'selected') {
      mesh.material.color.copy(base.clone().lerp(new THREE.Color(1, 1, 1), 0.45));
      mesh.material.emissive.setHex(0x38bdf8);
      mesh.material.emissiveIntensity = 0.72;
    } else if (state === 'hover') {
      mesh.material.color.copy(base.clone().lerp(new THREE.Color(1, 1, 1), 0.25));
      if (colorMode === 'real' && baseEmissive === 0) {
        mesh.material.emissive.setHex(0x38bdf8);
        mesh.material.emissiveIntensity = 0.28;
      } else {
        mesh.material.emissive.copy(emissiveColor);
        mesh.material.emissiveIntensity = Math.max(0.42, baseEmissive);
      }
    } else {
      mesh.material.color.copy(base);
      mesh.material.emissive.copy(emissiveColor);
      mesh.material.emissiveIntensity = baseEmissive;
    }
  }

  function refreshAllMeshColors() {
    Object.values(linkMeshes).forEach((mesh) => {
      if (mesh === selectedMesh) applyMeshMaterial(mesh, 'selected');
      else if (mesh === hoveredMesh) applyMeshMaterial(mesh, 'hover');
      else applyMeshMaterial(mesh, 'normal');
    });
  }

  const COLOR_MODE_LABELS = {
    real: 'Unitree H2 Finish (Warn ≥65°C)',
    avg: 'Motor Temp (Avg °C)',
    surface: 'Motor Temp (Surface °C)',
    winding: 'Motor Temp (Winding °C)',
    fault: 'Motor Fault State',
  };

  function setColorMode(nextMode) {
    colorMode = nextMode || 'real';
    document.querySelectorAll('#colorModeGroup .seg-btn').forEach((x) => {
      x.classList.toggle('active', x.dataset.cmode === colorMode);
    });
    const heatBtn = document.getElementById('toggleHeatmapBtn');
    if (heatBtn) heatBtn.classList.toggle('active', colorMode !== 'real');
    const lbl = document.getElementById('legendLabel');
    if (lbl) lbl.textContent = COLOR_MODE_LABELS[colorMode] || COLOR_MODE_LABELS.real;
    refreshAllMeshColors();
  }

  function parseVec3(str, fallback) {
    if (!str) return fallback;
    const parts = str.trim().split(/\s+/).map(parseFloat);
    return parts.length === 3 && parts.every(Number.isFinite) ? parts : fallback;
  }

  function parseURDF(urdfText) {
    const doc = new DOMParser().parseFromString(urdfText, 'text/xml');
    const links = {};
    const joints = {};

    const linkEls = doc.getElementsByTagName('link');
    for (let i = 0; i < linkEls.length; i++) {
      const el = linkEls[i];
      const name = el.getAttribute('name');
      const entry = { name, visual: null, materialName: 'white', visualXyz: [0, 0, 0], visualRpy: [0, 0, 0] };
      const visual = el.getElementsByTagName('visual')[0];
      if (visual) {
        const vOrig = visual.getElementsByTagName('origin')[0];
        if (vOrig) {
          entry.visualXyz = parseVec3(vOrig.getAttribute('xyz'), [0, 0, 0]);
          entry.visualRpy = parseVec3(vOrig.getAttribute('rpy'), [0, 0, 0]);
        }
        const geom = visual.getElementsByTagName('geometry')[0];
        const mesh = geom ? geom.getElementsByTagName('mesh')[0] : null;
        if (mesh) entry.visual = mesh.getAttribute('filename');
        const matEl = visual.getElementsByTagName('material')[0];
        if (matEl) entry.materialName = matEl.getAttribute('name') || 'white';
      }
      links[name] = entry;
    }

    const jointEls = doc.getElementsByTagName('joint');
    for (let i = 0; i < jointEls.length; i++) {
      const el = jointEls[i];
      const name = el.getAttribute('name');
      const type = el.getAttribute('type');
      const parent = el.getElementsByTagName('parent')[0].getAttribute('link');
      const child = el.getElementsByTagName('child')[0].getAttribute('link');
      const orig = el.getElementsByTagName('origin')[0];
      const xyz = orig ? parseVec3(orig.getAttribute('xyz'), [0, 0, 0]) : [0, 0, 0];
      const rpy = orig ? parseVec3(orig.getAttribute('rpy'), [0, 0, 0]) : [0, 0, 0];
      const axisEl = el.getElementsByTagName('axis')[0];
      const axis = axisEl ? parseVec3(axisEl.getAttribute('xyz'), [0, 0, 1]) : [0, 0, 1];
      joints[name] = { name, type, parent, child, xyz, rpy, axis };
    }
    return { links, joints };
  }

  const _camBox = new THREE.Box3();
  const _camCenter = new THREE.Vector3();
  const _camSize = new THREE.Vector3();

  function getRobotFraming() {
    let center = _camCenter.set(0, 0.92, 0);
    let size = _camSize.set(0.7, 1.82, 0.5);
    const yaw = robotRoot ? robotRoot.rotation.y : 0;
    if (robotRoot && Object.keys(linkMeshes).length > 0) {
      robotRoot.updateMatrixWorld(true);
      _camBox.setFromObject(robotRoot);
      if (!_camBox.isEmpty()) {
        _camBox.getCenter(center);
        _camBox.getSize(size);
      }
    }
    const aspect = camera ? Math.max(0.4, camera.aspect || 1) : 1.33;
    const vFov = THREE.MathUtils.degToRad(camera ? camera.fov : 44);
    const hFov = 2 * Math.atan(Math.tan(vFov / 2) * aspect);
    const fitV = (Math.max(size.y, 0.9) * 0.65) / Math.tan(vFov / 2);
    const fitH = (Math.max(size.x, size.z, 0.7) * 0.72) / Math.tan(hFov / 2);
    const dist = Math.max(2.15, fitV, fitH);
    return { center: center.clone(), size: size.clone(), dist, yaw };
  }

  function setChaseCamera(enabled) {
    chaseCamera = !!enabled;
    const btn = document.getElementById('toggleChaseBtn');
    if (btn) btn.classList.toggle('active', chaseCamera);
    if (chaseCamera) {
      userMovedCamera = true;
      document.querySelectorAll('[data-cam-preset]').forEach((b) => b.classList.remove('active'));
    }
  }

  function setCameraPreset(preset) {
    if (!camera || !controls) return;
    setChaseCamera(false);
    const { center, size, dist, yaw } = getRobotFraming();
    const fx = Math.sin(yaw);
    const fz = Math.cos(yaw);
    const rx = Math.cos(yaw);
    const rz = -Math.sin(yaw);

    camera.up.set(0, 1, 0);
    controls.target.copy(center);

    if (preset === 'front') {
      camera.position.set(center.x + fx * dist, center.y + 0.12, center.z + fz * dist);
    } else if (preset === 'side') {
      camera.position.set(center.x + rx * dist, center.y + 0.12, center.z + rz * dist);
    } else if (preset === 'top') {
      const topDist = Math.max(
        2.4,
        (Math.max(size.x, size.z, 0.9) * 1.15) / Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2)
      );
      camera.position.set(center.x + fx * 0.02, center.y + topDist, center.z + fz * 0.02);
    } else {
      const dx = 0.56 * rx + 0.80 * fx;
      const dz = 0.56 * rz + 0.80 * fz;
      const norm = Math.hypot(dx, dz) || 1;
      camera.position.set(
        center.x + (dx / norm) * dist * 1.08,
        center.y + 0.28,
        center.z + (dz / norm) * dist * 1.08
      );
    }
    controls.update();

    document.querySelectorAll('[data-cam-preset]').forEach((b) => {
      b.classList.toggle('active', preset !== 'reset' && b.dataset.camPreset === preset);
    });
  }

  function resizeViewport() {
    const container = document.getElementById('canvas-container');
    if (!container || !camera || !renderer) return;
    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }

  function initScene() {
    const container = document.getElementById('canvas-container');
    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(44, Math.max(1, container.clientWidth) / Math.max(1, container.clientHeight), 0.05, 40);
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.addEventListener('start', () => {
      userMovedCamera = true;
      if (chaseCamera) setChaseCamera(false);
    });
    setCameraPreset('reset');

    scene.add(new THREE.AmbientLight(0xf1f5f9, 0.55));
    const keyLight = new THREE.DirectionalLight(0xffffff, 0.90);
    keyLight.position.set(2.5, 4.5, 3.5);
    scene.add(keyLight);
    const fillLight = new THREE.DirectionalLight(0xdbe4f0, 0.35);
    fillLight.position.set(-2.8, 2.2, 2.2);
    scene.add(fillLight);
    const rimLight = new THREE.DirectionalLight(0xcbd5e1, 0.35);
    rimLight.position.set(0.0, 2.5, -3.2);
    scene.add(rimLight);

    applySceneTheme(document.documentElement.dataset.theme === 'dark' ? 'dark' : 'light');

    robotRoot = new THREE.Group();
    robotRoot.position.y = H2_STAND_Y;
    scene.add(robotRoot);

    robotTiltWrapper = new THREE.Group();
    robotRoot.add(robotTiltWrapper);

    robotTiltGroup = new THREE.Group();
    // Map URDF (+X front, +Y left, +Z up) -> Three.js (+Z front, +X right, +Y up)
    robotTiltGroup.rotation.set(-Math.PI / 2, 0, -Math.PI / 2);
    robotTiltWrapper.add(robotTiltGroup);

    if ('ResizeObserver' in window) {
      new ResizeObserver(resizeViewport).observe(container);
    }
    window.addEventListener('resize', resizeViewport);

    // Tap/Click selection (ignore orbit drags > 6 px)
    let downX = 0, downY = 0;
    renderer.domElement.addEventListener('pointerdown', (e) => { downX = e.clientX; downY = e.clientY; });
    renderer.domElement.addEventListener('pointerup', (e) => {
      if (Math.hypot(e.clientX - downX, e.clientY - downY) > 6) return;
      const rect = renderer.domElement.getBoundingClientRect();
      pointerNdc.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      pointerNdc.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(pointerNdc, camera);
      const hits = raycaster.intersectObjects(Object.values(linkMeshes), false);
      if (hits.length > 0 && hits[0].object.userData && hits[0].object.userData.motorData) {
        selectMotor(hits[0].object.userData.motorData.motor_id);
      } else {
        clearMotorSelection();
      }
    });
  }

  async function loadRobotModel() {
    const prog = document.getElementById('loadingProgress');
    const [urdfText, mapping] = await Promise.all([
      fetch('/api/urdf').then((r) => r.text()),
      fetch('/api/motor_mapping').then((r) => r.json()),
    ]);
    motorMapping = mapping;
    const { links, joints } = parseURDF(urdfText);

    for (const ln in links) {
      const grp = new THREE.Group();
      grp.name = ln;
      linkObjects[ln] = grp;
    }

    const loader = new THREE.STLLoader();
    const visualNames = Object.keys(links).filter((n) => links[n].visual);
    let loaded = 0;

    await Promise.all(visualNames.map(async (linkName) => {
      const link = links[linkName];
      const meshPath = link.visual.replace(/^meshes\//, '/assets/h2/meshes/');
      try {
        const geo = await new Promise((res, rej) => loader.load(meshPath, res, undefined, rej));
        geo.computeVertexNormals();
        const realStyle = getRealRobotStyle(linkName, link.materialName);
        const mat = new THREE.MeshPhongMaterial({
          color: realStyle.color,
          specular: realStyle.specular,
          shininess: realStyle.shininess,
          emissive: 0x000000,
          emissiveIntensity: 0.0,
        });
        const mesh = new THREE.Mesh(geo, mat);
        mesh.name = linkName;
        mesh.userData.linkName = linkName;
        mesh.userData.materialName = link.materialName || 'white';
        mesh.position.set(link.visualXyz[0], link.visualXyz[1], link.visualXyz[2]);
        mesh.rotation.set(link.visualRpy[0], link.visualRpy[1], link.visualRpy[2], 'ZYX');
        linkObjects[linkName].add(mesh);
        linkMeshes[linkName] = mesh;
      } catch (err) {
        console.warn(`STL load warning for ${linkName}:`, err);
      } finally {
        loaded++;
        if (prog) prog.textContent = `Loading meshes... ${Math.round((loaded / visualNames.length) * 100)}% (${loaded}/${visualNames.length})`;
      }
    }));

    if (linkObjects.pelvis) robotTiltGroup.add(linkObjects.pelvis);

    for (const jn in joints) {
      const j = joints[jn];
      const pObj = linkObjects[j.parent];
      const cObj = linkObjects[j.child];
      if (!pObj || !cObj) continue;
      const pivot = new THREE.Group();
      pivot.position.set(j.xyz[0], j.xyz[1], j.xyz[2]);
      const origQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(j.rpy[0], j.rpy[1], j.rpy[2], 'ZYX'));
      pivot.quaternion.copy(origQuat);
      pivot.userData.originalQuaternion = origQuat.clone();
      jointData[jn] = {
        pivot,
        axis: new THREE.Vector3(j.axis[0], j.axis[1], j.axis[2]).normalize(),
        type: j.type,
        childLink: j.child,
      };
      pObj.add(pivot);
      cObj.position.set(0, 0, 0);
      cObj.rotation.set(0, 0, 0);
      pivot.add(cObj);
    }

    const m2m = motorMapping.motor_to_mesh || {};
    for (const mid in m2m) {
      for (const jn in jointData) {
        if (jointData[jn].childLink === m2m[mid]) {
          motorToJoint[mid] = jn;
          break;
        }
      }
    }
    const ls = document.getElementById('loadingScreen');
    if (ls) ls.classList.add('done');
    groundRobotToFloor();
    setCameraPreset('reset');
  }

  function groundRobotToFloor() {
    if (!robotRoot) return;
    robotRoot.updateMatrixWorld(true);
    _footBox.makeEmpty();
    let hasFoot = false;
    for (let i = 0; i < FOOT_LINKS.length; i++) {
      const m = linkMeshes[FOOT_LINKS[i]];
      if (m) {
        _tmpBox.setFromObject(m);
        if (!_tmpBox.isEmpty()) {
          _footBox.union(_tmpBox);
          hasFoot = true;
        }
      }
    }
    if (!hasFoot && robotTiltGroup) {
      _footBox.setFromObject(robotTiltGroup);
    }
    if (!_footBox.isEmpty() && Number.isFinite(_footBox.min.y)) {
      robotRoot.position.y -= _footBox.min.y;
    }
  }

  function updateRobotFloorPose(odom) {
    if (!robotRoot || !odom) return;
    const x = Number(odom.x);
    const y = Number(odom.y);
    const yaw = Number(odom.yaw);
    if (Number.isFinite(x)) robotRoot.position.z = x;
    if (Number.isFinite(y)) robotRoot.position.x = y;
    if (Number.isFinite(yaw)) robotRoot.rotation.set(0, yaw, 0);
  }

  const _tmpQ = new THREE.Quaternion();
  function updateMotorPositions(positions) {
    if (!positions || !positions.length || !showPositions) return;
    for (let i = 0; i < positions.length; i++) {
      const p = positions[i];
      const jn = motorToJoint[p.motor_id];
      const j = jn ? jointData[jn] : null;
      if (j && (j.type === 'revolute' || j.type === 'continuous')) {
        _tmpQ.setFromAxisAngle(j.axis, p.position);
        j.pivot.quaternion.copy(j.pivot.userData.originalQuaternion).multiply(_tmpQ);
      }
    }
  }

  function resetAllJointPositions() {
    for (const jn in jointData) {
      const p = jointData[jn].pivot;
      if (p && p.userData.originalQuaternion) p.quaternion.copy(p.userData.originalQuaternion);
    }
    groundRobotToFloor();
  }

  function updatePelvisTilt(imu) {
    const target = robotTiltWrapper || robotRoot;
    if (!target) return;
    if (!followPelvisTilt || !imu || !imu.rpy) {
      target.rotation.set(0, 0, 0);
      return;
    }
    const [roll, pitch] = imu.rpy;
    target.rotation.set(pitch, 0, roll);
  }

  function drawHorizon(rollRad = 0, pitchRad = 0) {
    const c = document.getElementById('horizonCanvas');
    if (!c) return;
    const ctx = c.getContext('2d');
    const w = c.width, h = c.height;
    ctx.save();
    ctx.clearRect(0, 0, w, h);
    ctx.translate(w / 2, h / 2);
    ctx.rotate(-rollRad);
    const py = Math.max(-22, Math.min(22, pitchRad * 32));
    ctx.fillStyle = '#0c4a6e';
    ctx.fillRect(-w, -h, w * 2, h + py);
    ctx.fillStyle = '#451a03';
    ctx.fillRect(-w, py, w * 2, h);
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(-w, py);
    ctx.lineTo(w, py);
    ctx.stroke();
    ctx.restore();
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(w / 2 - 12, h / 2);
    ctx.lineTo(w / 2 + 12, h / 2);
    ctx.stroke();
  }

  // ------------------------------------------------------------------ Render Dynamic Catalog UI
  function buildCatalogUI(cat) {
    catalog = cat;

    // 1. FSM Grid
    const fsmGrid = document.getElementById('fsmGrid');
    if (fsmGrid) {
      fsmGrid.innerHTML = cat.fsm_modes.map((f) => {
        const cls = f.tone === 'danger' ? 'danger' : (f.category === 'loco' ? 'primary' : '');
        const tag = f.confirm ? ' · 2-tap' : '';
        return `<button class="btn ${cls}" data-fsm-btn="${f.id}" data-confirm="${f.confirm ? 'true' : 'false'}" title="${escapeHtml(f.note)}">
          <span>${escapeHtml(f.name)}</span>
          <small>FSM ${f.id}${tag}</small>
        </button>`;
      }).join('');
    }

    // 2. RC Modes grouped with their respective actions
    const rcGrid = document.getElementById('rcControlGrid');
    if (rcGrid) {
      const renderRcBtn = (cid, spec) => {
        const cls = spec.priority === 'estop' ? 'danger' : (spec.category === 'motion' ? 'primary' : '');
        const tag = spec.confirm ? ' · 2-tap' : '';
        const sub = (spec.clearance ? `${spec.combo} · ${spec.clearance}` : spec.combo) + tag;
        return `<button class="btn ${cls}" data-rc-cmd="${escapeHtml(cid)}" data-confirm="${spec.confirm ? 'true' : 'false'}" title="${escapeHtml(spec.note || '')}">
          <span>${escapeHtml(spec.label)}</span>
          <small>${escapeHtml(sub)}</small>
        </button>`;
      };

      const groupDefs = [
        { title: 'Locomotion & Showcase Modes', sub: 'hold 2s', ids: ['regular_mode', 'running_mode', 'boxing_mode', 'ballet_mode'] },
        { title: 'Dance Mode & Routines', sub: 'enter Dance Mode first', ids: ['dance_mode', 'dance_estop', 'dance_1', 'dance_2', 'dance_3', 'dance_4'] },
        { title: 'Kung Fu Mode & Moves', sub: 'enter Kung Fu Mode first', ids: ['kungfu_mode', 'kungfu_1', 'kungfu_2', 'kungfu_3', 'kungfu_4'] },
        { title: 'Box Out / In Sequences', sub: 'crating workflow', ids: ['box_out', 'box_in', 'box_prev', 'box_next'] },
      ];

      const used = new Set();
      const sections = groupDefs.map((g) => {
        const btns = g.ids.filter((id) => cat.rc_commands[id]).map((id) => {
          used.add(id);
          return renderRcBtn(id, cat.rc_commands[id]);
        });
        if (!btns.length) return '';
        return `<div class="rc-group">
          <div class="rc-group-head"><span>${escapeHtml(g.title)}</span><span class="mono">${escapeHtml(g.sub)}</span></div>
          <div class="btn-grid">${btns.join('')}</div>
        </div>`;
      }).filter(Boolean);

      const extras = Object.entries(cat.rc_commands)
        .filter(([id, spec]) => !used.has(id) && ['motion', 'dance', 'kungfu', 'box'].includes(spec.category));
      if (extras.length) {
        sections.push(`<div class="rc-group">
          <div class="rc-group-head"><span>Other RC Commands</span><span class="mono">misc</span></div>
          <div class="btn-grid">${extras.map(([id, spec]) => renderRcBtn(id, spec)).join('')}</div>
        </div>`);
      }
      rcGrid.innerHTML = sections.join('');
    }

    // 3. Arm Actions
    const armGrid = document.getElementById('armActionGrid');
    if (armGrid) {
      armGrid.innerHTML = cat.arm_actions.filter((a) => a.id !== 99).map((a) => `
        <button class="btn" data-arm-action="${a.id}">
          <span>${escapeHtml(a.label)}</span>
          <small>arm #${a.id}</small>
        </button>
      `).join('');
    }

    // 4. Sport Arm Tasks
    const sportTaskGrid = document.getElementById('sportArmTaskGrid');
    if (sportTaskGrid) {
      sportTaskGrid.innerHTML = cat.sport_arm_tasks.map((t) => `
        <button class="btn" data-sport-task="${t.id}">
          <span>${escapeHtml(t.label)}</span>
          <small>7106 · task ${t.id}</small>
        </button>
      `).join('');
    }

    // 5. Hand Presets & Finger Sliders
    const handGrid = document.getElementById('handPresetGrid');
    if (handGrid) {
      handGrid.innerHTML = Object.entries(cat.hand_presets).map(([k, v]) => `
        <button class="btn inline" data-hand-preset="${escapeHtml(k)}">${escapeHtml(v.label)}</button>
      `).join('');
    }
    const fList = document.getElementById('fingerSlidersList');
    if (fList) {
      fList.innerHTML = cat.finger_names.map((name, idx) => `
        <div class="finger-row">
          <span>${escapeHtml(name)}</span>
          <input type="range" class="finger-slider" id="fingerSlider_${idx}" data-idx="${idx}" min="0" max="100" step="1" value="0">
          <span class="mono" id="fingerVal_${idx}">0%</span>
          <span class="mono" id="fingerLive_${idx}" style="font-size:0.68rem;color:var(--muted);">L:-- R:--</span>
        </div>
      `).join('');
    }

    // 6. LED Presets
    const ledRow = document.getElementById('ledPresetRow');
    if (ledRow) {
      cat.led_presets.forEach((p) => {
        const b = document.createElement('button');
        b.className = 'mini-chip';
        b.textContent = p.label;
        b.addEventListener('click', () => apiPost('/api/h2/vui/led', { r: p.r, g: p.g, b: p.b }));
        ledRow.appendChild(b);
      });
    }
  }

  // ------------------------------------------------------------------ Motor Inspector & List
  function clearMotorSelection() {
    if (selectedMesh) applyMeshMaterial(selectedMesh, 'normal');
    selectedMesh = null;
    selectedMotorId = null;
    const card = document.getElementById('motorInspectorCard');
    if (card) card.classList.add('hidden');
    renderMotorList();
  }

  function selectMotor(motorId) {
    if (motorId === null || motorId === undefined || Number(motorId) === selectedMotorId) {
      clearMotorSelection();
      return;
    }
    selectedMotorId = Number(motorId);
    const m = motorMapById[selectedMotorId];
    const nextMesh = m ? linkMeshes[m.mesh_name] : null;
    if (selectedMesh && selectedMesh !== nextMesh) applyMeshMaterial(selectedMesh, 'normal');
    selectedMesh = nextMesh || null;
    if (selectedMesh) applyMeshMaterial(selectedMesh, 'selected');
    renderMotorInspector();
    renderMotorList();
  }

  function renderMotorInspector() {
    const card = document.getElementById('motorInspectorCard');
    const grid = document.getElementById('motorInfoGrid');
    const title = document.getElementById('motorInfoTitle');
    if (!card || !grid || selectedMotorId === null) return;
    const m = motorMapById[selectedMotorId];
    if (!m) return;
    card.classList.remove('hidden');
    title.textContent = `#${m.motor_id} ${m.motor_name}`;
    const deg = m.position !== undefined ? `${(m.position * 180 / Math.PI).toFixed(1)}°` : '--';
    grid.innerHTML = `
      <div class="kv-item"><span class="kv-k">Angle</span><span class="kv-v">${deg} (${Number(m.position || 0).toFixed(3)})</span></div>
      <div class="kv-item"><span class="kv-k">Vel / Torque</span><span class="kv-v">${Number(m.velocity || 0).toFixed(2)} / ${Number(m.torque || 0).toFixed(2)} Nm</span></div>
      <div class="kv-item"><span class="kv-k">Surf / Wind</span><span class="kv-v">${m.surface}° / ${m.winding}°C</span></div>
      <div class="kv-item"><span class="kv-k">Fault / Mode</span><span class="kv-v">${m.motorstate ? m.motorstate_hex : 'OK'} · M${m.mode ?? '-'}</span></div>
    `;
  }

  function renderMotorList() {
    const host = document.getElementById('motorList');
    const lbl = document.getElementById('motorCountLabel');
    if (!host) return;
    const motors = (latestPayload && latestPayload.temperatures) ? latestPayload.temperatures : [];
    let allowed = null;
    if (activeGroupFilter !== 'all' && activeGroupFilter !== 'faults') {
      const grp = (motorMapping.motor_groups || []).find((g) => g.id === activeGroupFilter);
      if (grp) allowed = new Set(grp.motors);
    }
    const filtered = motors.filter((m) => {
      if (activeGroupFilter === 'faults') return m.motorstate && m.motorstate !== 0;
      if (allowed) return allowed.has(m.motor_id);
      return true;
    });
    if (lbl) lbl.textContent = `${filtered.length} / ${motors.length}`;
    host.innerHTML = filtered.map((m) => {
      const tv = getMotorTemp(m);
      const cls = tv >= 75 ? 't-hot' : tv >= 55 ? 't-warn' : 't-ok';
      const deg = m.position !== undefined ? `${(m.position * 180 / Math.PI).toFixed(1)}°` : '--';
      const sel = selectedMotorId === m.motor_id ? ' selected' : '';
      const flt = (m.motorstate && m.motorstate !== 0) ? ' fault' : '';
      return `<div class="motor-row${sel}${flt}" data-motor-id="${m.motor_id}">
        <span class="mono">#${String(m.motor_id).padStart(2, '0')}</span>
        <span>${escapeHtml(m.motor_name)}</span>
        <span class="mono ${cls}">${Math.round(tv)}°C</span>
        <span class="mono">${deg}</span>
      </div>`;
    }).join('');
  }

  // ------------------------------------------------------------------ Telemetry Update Handler
  function handleTelemetryPayload(payload) {
    if (!payload) return;
    latestPayload = payload;
    const temps = payload.temperatures || [];
    const st = payload.status || {};
    const safety = st.safety || {};

    motorMapById = {};
    let minT = 999, maxT = -999, sumT = 0;
    temps.forEach((m) => {
      motorMapById[m.motor_id] = m;
      const tv = getMotorTemp(m);
      if (tv < minT) minT = tv;
      if (tv > maxT) maxT = tv;
      sumT += tv;
      const mesh = linkMeshes[m.mesh_name];
      if (mesh) mesh.userData.motorData = m;
    });

    if (temps.length) {
      const avgT = sumT / temps.length;
      const tsEl = document.getElementById('thermalSummaryVal');
      if (tsEl) tsEl.textContent = `${Math.round(minT)}° / ${avgT.toFixed(1)}° / ${Math.round(maxT)}°`;
      const hmEl = document.getElementById('hudMaxTemp');
      if (hmEl) hmEl.textContent = `${Math.round(maxT)}°C`;
    }

    refreshAllMeshColors();
    if (payload.positions && payload.positions.length) updateMotorPositions(payload.positions);
    updateRobotFloorPose(st.odom);
    updatePelvisTilt(st.imu_pelvis);
    groundRobotToFloor();
    if (
      !initialCameraFocused &&
      !userMovedCamera &&
      Object.keys(linkMeshes).length > 0 &&
      ((payload.positions && payload.positions.length > 0) || st.odom)
    ) {
      initialCameraFocused = true;
      resizeViewport();
      setCameraPreset('reset');
    }
    renderMotorList();
    renderMotorInspector();

    // Header status pills & dry-run banner
    const dryBanner = document.getElementById('dryRunBanner');
    if (dryBanner) dryBanner.classList.toggle('hidden', !st.dry_run);
    const trPill = document.getElementById('transportPill');
    if (trPill) {
      const trText = (st.transport || 'sim').toUpperCase();
      trPill.textContent = st.dry_run ? `${trText} · DRY-RUN` : trText;
    }

    const ddsPill = document.getElementById('ddsPill');
    const ddsDot = document.getElementById('ddsDot');
    const ddsText = document.getElementById('ddsText');
    if (ddsPill && ddsDot && ddsText) {
      if (st.simulate) {
        ddsPill.className = 'pill warn';
        ddsDot.className = 'dot warn';
        ddsText.textContent = `SIM · ${(st.dds_hz || 50).toFixed(0)} Hz`;
      } else if (st.dds_connected) {
        ddsPill.className = 'pill ok';
        ddsDot.className = 'dot ok';
        ddsText.textContent = `LIVE · ${(st.dds_hz || 0).toFixed(0)} Hz`;
      } else {
        ddsPill.className = 'pill err';
        ddsDot.className = 'dot err';
        ddsText.textContent = 'Waiting...';
      }
    }

    const activeFsm = safety.fsm_id ?? (st.motion_mode && st.motion_mode.fsm_id);
    const fsmName = safety.fsm_name || (st.motion_mode && st.motion_mode.fsm_name) || '--';
    const fsmPill = document.getElementById('fsmPill');
    if (fsmPill) fsmPill.textContent = activeFsm != null ? `FSM ${activeFsm}: ${fsmName}` : 'FSM: --';

    // Sync posture strip + FSM grid active & pending states
    const pendingFsmId = safety.pending_fsm ? safety.pending_fsm.fsm_id : null;
    document.querySelectorAll('[data-fsm], [data-fsm-btn]').forEach((btn) => {
      const fid = Number(btn.dataset.fsm ?? btn.dataset.fsmBtn);
      btn.setAttribute('aria-pressed', String(activeFsm === fid));
      btn.classList.toggle('active', activeFsm === fid);
      if (pendingFsmId === fid) btn.setAttribute('data-pending', 'true');
      else btn.removeAttribute('data-pending');
    });

    // E-Stop Banner
    const estopBanner = document.getElementById('estopBanner');
    if (estopBanner) estopBanner.classList.toggle('hidden', !safety.estop);

    // Battery Widget & Alerts
    const bms = st.bms;
    const battAlert = (st.alerts && st.alerts.battery) || { level: 'ok' };
    const thermAlert = (st.alerts && st.alerts.thermal) || { level: 'ok' };
    if (bms) {
      const soc = Math.max(0, Math.min(100, Number(bms.soc ?? 0)));
      const bw = document.getElementById('battWidget');
      const bp = document.getElementById('battPct');
      const bf = document.getElementById('battFill');
      if (bw) bw.setAttribute('data-state', battAlert.level === 'ok' ? '' : battAlert.level);
      if (bp) bp.textContent = `${soc}%`;
      if (bf) bf.setAttribute('width', String(Math.round((soc / 100) * 18)));
      const bs = document.getElementById('bmsSummaryVal');
      if (bs) bs.textContent = `${bms.voltage_v}V · ${bms.power_w}W`;
      const cd = document.getElementById('cellDeltaVal');
      if (cd) cd.textContent = `${bms.cell_delta_mv} mV (${bms.cell_min_mv}-${bms.cell_max_mv})`;
    }

    const faultPill = document.getElementById('faultPill');
    if (faultPill) {
      const nFaults = (thermAlert.fault_ids || []).length;
      if (nFaults > 0 || thermAlert.level === 'hot') {
        faultPill.className = 'pill err';
        faultPill.textContent = nFaults ? `FAULTS: ${nFaults}` : `HOT ${Math.round(thermAlert.hottest_temp)}°C`;
      } else if (thermAlert.level === 'warn') {
        faultPill.className = 'pill warn';
        faultPill.textContent = `Warm ${Math.round(thermAlert.hottest_temp)}°C`;
      } else {
        faultPill.className = 'pill ok';
        faultPill.textContent = temps.length ? `Max ${Math.round(maxT)}°C` : 'Nominal';
      }
    }

    // Combined Alert Banner
    const alertBanner = document.getElementById('alertBanner');
    const alertText = document.getElementById('alertBannerText');
    let alertKey = '';
    let alertMsg = '';
    let alertLvl = 'warn';
    if (battAlert.level === 'critical' || thermAlert.level === 'hot') {
      alertLvl = 'critical';
      alertKey = `${battAlert.level}:${thermAlert.level}`;
      alertMsg = battAlert.level === 'critical'
        ? `CRITICAL BATTERY (${bms ? bms.soc : '?'}%): Damp and recharge immediately.`
        : `CRITICAL MOTOR TEMP (${thermAlert.hottest_motor} ${thermAlert.hottest_temp}°C): Damp and cool.`;
    } else if (battAlert.level === 'low' || thermAlert.level === 'warn' || battAlert.imbalance_warn) {
      alertKey = `${battAlert.level}:${thermAlert.level}:${battAlert.imbalance_warn}`;
      alertMsg = battAlert.level === 'low'
        ? `Battery low (${bms ? bms.soc : '?'}%).`
        : (battAlert.imbalance_warn ? `18S cell imbalance >= 80 mV.` : `Motor warm (${thermAlert.hottest_motor} ${thermAlert.hottest_temp}°C).`);
    }
    if (alertBanner && alertText) {
      if (alertMsg && alertMutedFor !== alertKey) {
        alertBanner.setAttribute('data-level', alertLvl);
        alertBanner.dataset.key = alertKey;
        alertText.textContent = alertMsg;
        alertBanner.classList.remove('hidden');
      } else if (!alertMsg) {
        alertMutedFor = '';
        alertBanner.classList.add('hidden');
      }
    }

    // Horizon + Odom HUD
    const pImu = st.imu_pelvis;
    const tImu = st.imu_torso;
    if (pImu && pImu.rpy) {
      drawHorizon(pImu.rpy[0], pImu.rpy[1]);
      const prp = document.getElementById('hudPelvisRP');
      if (prp) prp.textContent = `${pImu.rpy_deg[0]}° / ${pImu.rpy_deg[1]}°`;
      if (tImu && tImu.rpy_deg) {
        const dRP = Math.hypot(pImu.rpy_deg[0] - tImu.rpy_deg[0], pImu.rpy_deg[1] - tImu.rpy_deg[1]).toFixed(1);
        const dtEl = document.getElementById('hudImuDelta');
        if (dtEl) dtEl.textContent = `${dRP}°`;
      }
    }
    const odom = st.odom;
    if (odom) {
      const hp = document.getElementById('hudOdomPose');
      const hv = document.getElementById('hudOdomVel');
      if (hp) hp.textContent = `${odom.x.toFixed(2)}, ${odom.y.toFixed(2)} (${(odom.yaw * 180 / Math.PI).toFixed(0)}°)`;
      if (hv) hv.textContent = `${Math.hypot(odom.vx, odom.vy).toFixed(2)} m/s`;
      document.getElementById('velOdomX').textContent = odom.vx.toFixed(2);
      document.getElementById('velOdomY').textContent = odom.vy.toFixed(2);
      document.getElementById('velOdomW').textContent = odom.omega.toFixed(2);
    }

    // Velocity Cmd readout & meter
    const vr = safety.vel_req || [0, 0, 0];
    document.getElementById('velCmdX').textContent = Number(vr[0]).toFixed(2);
    document.getElementById('velCmdY').textContent = Number(vr[1]).toFixed(2);
    document.getElementById('velCmdW').textContent = Number(vr[2]).toFixed(2);
    const spdDenom = Math.max(0.8, Number(document.getElementById('linLimitSlider')?.value || 0.8), runtimeCfg.limits.max_vx || 2.5);
    const spdPct = Math.min(100, Math.round((Math.hypot(vr[0], vr[1]) / spdDenom) * 100));
    const smf = document.getElementById('speedMeterFill');
    if (smf) smf.style.width = `${spdPct}%`;

    // Mainboard & PC2
    if (st.mainboard) {
      document.getElementById('mbTempVal').textContent = `${st.mainboard.temp_max ?? '--'}°C`;
    }
    if (st.pc2) {
      document.getElementById('pc2CpuRamVal').textContent = `${st.pc2.cpu_percent ?? '--'}% / ${st.pc2.memory_percent ?? '--'}%`;
      document.getElementById('pc2TempUpVal').textContent = `${st.pc2.cpu_temp_c ?? '--'}°C`;
    }

    // Motion mode & Arm SDK
    if (st.motion_mode) {
      const ms = document.getElementById('msModeVal');
      if (ms) ms.textContent = `${st.motion_mode.name || '--'} (form ${st.motion_mode.form || '0'})`;
      armSdkEnabled = !!st.motion_mode.arm_sdk;
      const ab = document.getElementById('armSdkToggleBtn');
      if (ab) {
        ab.textContent = `Arm SDK: ${armSdkEnabled ? 'ON' : 'OFF'}`;
        ab.classList.toggle('active', armSdkEnabled);
      }
      const bm = Number(st.motion_mode.balance_mode || 0);
      document.getElementById('balStandBtn').classList.toggle('active', bm === 0);
      document.getElementById('balContBtn').classList.toggle('active', bm === 1);
    }

    // VUI ASR & Services
    if (st.vui && st.vui.asr_log) {
      const box = document.getElementById('asrLogBox');
      if (box && st.vui.asr_log.length) {
        box.innerHTML = st.vui.asr_log.slice(-5).map((a) => `<div>${escapeHtml(a.text || JSON.stringify(a))}</div>`).join('');
      }
    }
    if (st.pkg_version) {
      const pv = document.getElementById('pkgVersionText');
      if (pv) pv.textContent = `Firmware: ${st.pkg_version.packageVersion || '--'}`;
    }
    if (Array.isArray(st.services)) {
      const tb = document.getElementById('servicesTableBody');
      if (tb) {
        tb.innerHTML = st.services.map((svc) => {
          const isOn = Number(svc.status) === 0;
          const prot = svc.protect ? ' (Protected)' : '';
          const nextSw = !isOn;
          const confirmAttr = (!nextSw && svc.name === 'ai_sport') ? 'true' : 'false';
          return `<tr>
            <td class="mono">${escapeHtml(svc.name)}${prot}</td>
            <td><span class="pill ${isOn ? 'ok' : 'warn'}">${isOn ? 'ON' : 'OFF'}</span></td>
            <td><button class="mini-chip" data-svc-name="${escapeHtml(svc.name)}" data-svc-sw="${nextSw}" data-confirm="${confirmAttr}" ${svc.protect ? 'disabled' : ''}>${isOn ? 'Disable' : 'Enable'}</button></td>
          </tr>`;
        }).join('');
      }
    }

    // BrainCo Hands
    if (st.hands) {
      const h = st.hands;
      const lp = document.getElementById('leftHandPill');
      const rp = document.getElementById('rightHandPill');
      if (lp) lp.className = `pill ${h.left && h.left.connected ? 'ok' : ''}`;
      if (rp) rp.className = `pill ${h.right && h.right.connected ? 'ok' : ''}`;
      const portsEl = document.getElementById('handPortsText');
      if (portsEl) portsEl.textContent = h.serial_ports && h.serial_ports.length ? `Ports: ${h.serial_ports.join(', ')}` : 'Ports: none';
      const sBtn = document.getElementById('handStartSvcBtn');
      const pBtn = document.getElementById('handStopSvcBtn');
      if (sBtn && pBtn) {
        sBtn.classList.toggle('hidden', !!h.service_running);
        pBtn.classList.toggle('hidden', !h.service_running || !!st.simulate);
      }
      for (let i = 0; i < 6; i++) {
        const el = document.getElementById(`fingerLive_${i}`);
        if (!el) continue;
        const lv = h.left && h.left.connected ? `${Math.round(h.left.positions[i] * 100)}%` : '--';
        const rv = h.right && h.right.connected ? `${Math.round(h.right.positions[i] * 100)}%` : '--';
        el.textContent = `L:${lv} R:${rv}`;
      }
    }

    // Simulator Fault Card visibility
    const simCard = document.getElementById('simFaultCard');
    if (simCard) simCard.classList.toggle('hidden', st.transport !== 'sim');

    // Event Log
    renderEventLog(st.events || []);
  }

  function renderEventLog(events) {
    const host = document.getElementById('eventLogList');
    if (!host) return;
    const filtered = events.filter((e) => {
      if (activeLogFilter === 'warn') return e.level === 'warn' || e.level === 'error';
      if (activeLogFilter === 'rpc') return e.level === 'rpc' || e.source === 'rpc';
      return true;
    }).slice().reverse();
    host.innerHTML = filtered.map((e) => {
      const ts = new Date((e.t || 0) * 1000).toLocaleTimeString();
      return `<div class="log-row lvl-${escapeHtml(e.level)}">
        <div class="log-meta"><span>${escapeHtml(e.source)} · ${escapeHtml(e.level.toUpperCase())}</span><span>${ts}</span></div>
        <div>${escapeHtml(e.text)}</div>
      </div>`;
    }).join('');
  }

  // ------------------------------------------------------------------ Topics Tab On-Demand Polling
  async function refreshTopics() {
    if (activeTab !== 'topics') return;
    try {
      const data = await fetch('/api/topics?active=1').then((r) => r.json());
      const rows = (data.active && data.active.length) ? data.active : (data.reference || []);
      const q = (document.getElementById('topicFilterInput').value || '').toLowerCase();
      const tb = document.getElementById('topicsTableBody');
      if (!tb) return;
      tb.innerHTML = rows
        .filter((r) => !q || `${r.topic} ${r.type} ${r.role || ''}`.toLowerCase().includes(q))
        .map((r) => `<tr>
          <td class="mono">${escapeHtml(r.topic)}</td>
          <td><div>${escapeHtml(r.role || '')}</div><small class="mono" style="color:var(--muted);">${escapeHtml(r.type)}</small></td>
          <td class="mono">${Number(r.hz || 0).toFixed(1)}</td>
          <td><span class="pill ${r.status === 'ok' ? 'ok' : 'warn'}">${escapeHtml(r.status || 'ok')}</span></td>
        </tr>`).join('');
    } catch (_) {}
  }

  function setActiveTab(tabName) {
    activeTab = tabName;
    document.querySelectorAll('#dockTabs .tab').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.tab === tabName)));
    document.querySelectorAll('.tabpane').forEach((p) => p.classList.toggle('active', p.dataset.pane === tabName));
    if (topicsTimer) {
      clearInterval(topicsTimer);
      topicsTimer = null;
    }
    if (tabName === 'topics') {
      refreshTopics();
      topicsTimer = setInterval(refreshTopics, 1500);
    }
    if (window.innerWidth <= 760) {
      const dock = document.getElementById('operatorDock');
      if (dock && hdrEl) {
        const y = dock.getBoundingClientRect().top + window.scrollY - hdrEl.offsetHeight;
        if (window.scrollY < y - 4) window.scrollTo({ top: y, behavior: 'smooth' });
      }
    }
  }

  // ------------------------------------------------------------------ Teleop (Keyboard + Touch Joystick)
  const pressedKeys = new Set();
  let kbTimer = null;
  let lastKbNonZero = false;

  function sendVelocity(vx, vy, omega) {
    if (socket && socket.connected) {
      socket.emit('h2_velocity', { vx, vy, omega, duration: 0.5 });
    } else {
      apiPost('/api/h2/velocity', { vx, vy, omega, duration: 0.5 });
    }
  }

  function stepKeyboardDrive() {
    const lin = parseFloat(document.getElementById('linLimitSlider').value || '0.4');
    const ang = parseFloat(document.getElementById('angLimitSlider').value || '0.5');
    const half = (pressedKeys.has('ShiftLeft') || pressedKeys.has('ShiftRight')) ? 0.5 : 1.0;
    const vx = ((pressedKeys.has('KeyW') ? 1 : 0) - (pressedKeys.has('KeyS') ? 1 : 0)) * lin * half;
    const vy = ((pressedKeys.has('KeyQ') ? 1 : 0) - (pressedKeys.has('KeyE') ? 1 : 0)) * lin * 0.6 * half;
    const om = ((pressedKeys.has('KeyA') ? 1 : 0) - (pressedKeys.has('KeyD') ? 1 : 0)) * ang * half;
    const moving = Math.abs(vx) > 1e-4 || Math.abs(vy) > 1e-4 || Math.abs(om) > 1e-4;
    if (moving || lastKbNonZero) {
      sendVelocity(vx, vy, om);
      lastKbNonZero = moving;
    }
    if (!moving && kbTimer) {
      clearInterval(kbTimer);
      kbTimer = null;
    }
  }

  function stopAllTeleop() {
    pressedKeys.clear();
    document.querySelectorAll('.keys .key').forEach((k) => k.classList.remove('on'));
    if (kbTimer) { clearInterval(kbTimer); kbTimer = null; }
    lastKbNonZero = false;
    sendVelocity(0, 0, 0);
  }

  function initTouchDrivingJoystick() {
    const base = document.getElementById('joyDriveBase');
    const knob = document.getElementById('joyDriveKnob');
    const strafeL = document.getElementById('joyStrafeL');
    const strafeR = document.getElementById('joyStrafeR');
    const speedLbl = document.getElementById('joySpeedLbl');
    const linSlider = document.getElementById('linLimitSlider');
    let activePtr = null;
    let strafeSign = 0;
    let joyNx = 0, joyNy = 0;
    let joyTimer = null;

    const syncSpeedLbl = () => {
      if (speedLbl && linSlider) speedLbl.textContent = `${Number(linSlider.value).toFixed(2)} m/s`;
    };
    syncSpeedLbl();

    document.getElementById('joySpeedDn').addEventListener('click', () => {
      linSlider.value = Math.max(0.10, Number(linSlider.value) - 0.10).toFixed(2);
      document.getElementById('linLimitVal').textContent = Number(linSlider.value).toFixed(2);
      syncSpeedLbl();
    });
    document.getElementById('joySpeedUp').addEventListener('click', () => {
      linSlider.value = Math.min(0.80, Number(linSlider.value) + 0.10).toFixed(2);
      document.getElementById('linLimitVal').textContent = Number(linSlider.value).toFixed(2);
      syncSpeedLbl();
    });

    const emitJoy = () => {
      const maxLin = parseFloat(linSlider.value || '0.4');
      const maxAng = parseFloat(document.getElementById('angLimitSlider').value || '0.5');
      const vx = shapeStick(joyNy) * maxLin;
      const om = -shapeStick(joyNx) * maxAng;
      const vy = strafeSign * maxLin * 0.6;
      sendVelocity(vx, vy, om);
    };

    const ensureLoop = () => {
      const active = activePtr !== null || strafeSign !== 0;
      if (active && !joyTimer) {
        emitJoy();
        joyTimer = setInterval(emitJoy, 120);
      } else if (!active && joyTimer) {
        clearInterval(joyTimer);
        joyTimer = null;
        sendVelocity(0, 0, 0);
      }
    };

    const applyPtr = (e) => {
      const rect = base.getBoundingClientRect();
      const maxR = rect.width / 2 - 22;
      let dx = e.clientX - (rect.left + rect.width / 2);
      let dy = e.clientY - (rect.top + rect.height / 2);
      const dist = Math.hypot(dx, dy);
      if (dist > maxR && dist > 0) { dx = (dx / dist) * maxR; dy = (dy / dist) * maxR; }
      knob.style.transform = `translate(${dx}px, ${dy}px)`;
      joyNx = dx / maxR;
      joyNy = -dy / maxR;
    };

    const releasePtr = () => {
      activePtr = null;
      joyNx = 0; joyNy = 0;
      base.classList.remove('on');
      knob.style.transform = 'translate(0px, 0px)';
      ensureLoop();
    };

    base.addEventListener('pointerdown', (e) => {
      activePtr = e.pointerId;
      base.setPointerCapture(e.pointerId);
      base.classList.add('on');
      applyPtr(e);
      ensureLoop();
    });
    base.addEventListener('pointermove', (e) => { if (activePtr === e.pointerId) applyPtr(e); });
    base.addEventListener('pointerup', (e) => { if (activePtr === e.pointerId) releasePtr(); });
    base.addEventListener('pointercancel', (e) => { if (activePtr === e.pointerId) releasePtr(); });

    [strafeL, strafeR].forEach((btn) => {
      const sign = Number(btn.dataset.vy);
      btn.addEventListener('pointerdown', (e) => {
        btn.setPointerCapture(e.pointerId);
        btn.classList.add('on');
        strafeSign = sign;
        ensureLoop();
      });
      const end = () => {
        btn.classList.remove('on');
        strafeSign = 0;
        ensureLoop();
      };
      btn.addEventListener('pointerup', end);
      btn.addEventListener('pointercancel', end);
    });

    window.addEventListener('blur', () => { releasePtr(); strafeSign = 0; ensureLoop(); });
    document.addEventListener('visibilitychange', () => { if (document.hidden) { releasePtr(); strafeSign = 0; ensureLoop(); } });
  }

  // ------------------------------------------------------------------ Event Bindings
  function bindUIEvents() {
    // Tabs
    document.getElementById('dockTabs').addEventListener('click', (e) => {
      const t = e.target.closest('.tab');
      if (t) setActiveTab(t.dataset.tab);
    });

    // Camera presets + joystick toggle
    document.querySelectorAll('[data-cam-preset]').forEach((b) => {
      b.addEventListener('click', () => setCameraPreset(b.dataset.camPreset));
    });
    document.getElementById('resetCamBtn').addEventListener('click', () => setCameraPreset('reset'));
    const chaseBtn = document.getElementById('toggleChaseBtn');
    if (chaseBtn) {
      chaseBtn.addEventListener('click', () => setChaseCamera(!chaseCamera));
    }
    document.getElementById('toggleJoyBtn').addEventListener('click', function () {
      const joy = document.getElementById('touchJoy');
      const showing = getComputedStyle(joy).display !== 'none';
      joy.style.display = showing ? 'none' : 'grid';
      this.classList.toggle('active', !showing);
    });

    // Header E-Stop & Release
    document.getElementById('estopBtn').addEventListener('click', () => {
      if (navigator.vibrate) navigator.vibrate([40, 20, 40]);
      stopAllTeleop();
      apiPost('/api/h2/estop', { reason: 'Header E-Stop button' });
    });
    document.getElementById('releaseEstopBtn').addEventListener('click', () => apiPost('/api/h2/release_estop'));
    document.getElementById('muteAlertBtn').addEventListener('click', () => {
      const ab = document.getElementById('alertBanner');
      alertMutedFor = ab.dataset.key || 'muted';
      ab.classList.add('hidden');
    });

    // Header Posture Strip
    document.getElementById('headerPostureStrip').addEventListener('click', (e) => {
      const b = e.target.closest('[data-fsm]');
      if (!b) return;
      apiPost('/api/h2/fsm', { fsm_id: Number(b.dataset.fsm), confirmed: true });
    });

    // Control Tab Delegated Clicks (FSMs + RC Dance/Box)
    document.getElementById('fsmGrid').addEventListener('click', (e) => {
      const b = e.target.closest('[data-fsm-btn]');
      if (!b) return;
      const fid = Number(b.dataset.fsmBtn);
      const fire = () => apiPost('/api/h2/fsm', { fsm_id: fid, confirmed: true });
      if (b.dataset.confirm === 'true') withConfirm(b, `FSM ${fid}`, fire);
      else fire();
    });

    document.getElementById('rcControlGrid').addEventListener('click', (e) => {
      const b = e.target.closest('[data-rc-cmd]');
      if (!b) return;
      const cid = b.dataset.rcCmd;
      const fire = () => {
        apiPost('/api/remote/command', { command: cid, confirmed: true });
        const ls = document.getElementById('linLimitSlider');
        const lv = document.getElementById('linLimitVal');
        const jl = document.getElementById('joySpeedLbl');
        if (ls) {
          const cur = Number(ls.value);
          let next = null;
          if (cid === 'running_mode' && cur < 1.20) next = 1.80;
          else if (cid === 'regular_mode' && cur > 0.80) next = 0.60;
          if (next !== null) {
            ls.value = String(next);
            if (lv) lv.textContent = next.toFixed(2);
            if (jl) jl.textContent = `${next.toFixed(2)} m/s`;
          }
        }
      };
      if (b.dataset.confirm === 'true') withConfirm(b, cid, fire);
      else fire();
    });

    // Gait, Height, Speed Mode, Arm SDK, StopMove
    document.getElementById('balStandBtn').addEventListener('click', () => apiPost('/api/h2/balance', { mode: 0 }));
    document.getElementById('balContBtn').addEventListener('click', () => apiPost('/api/h2/balance', { mode: 1 }));
    document.getElementById('standHeightSlider').addEventListener('input', function () {
      document.getElementById('standHeightVal').textContent = `${Number(this.value).toFixed(2)} m`;
    });
    document.getElementById('standHeightSlider').addEventListener('change', function () {
      apiPost('/api/h2/height', { kind: 'stand', value: Number(this.value) });
    });
    document.getElementById('swingHeightSlider').addEventListener('input', function () {
      document.getElementById('swingHeightVal').textContent = `${Number(this.value).toFixed(2)} m`;
    });
    document.getElementById('swingHeightSlider').addEventListener('change', function () {
      apiPost('/api/h2/height', { kind: 'swing', value: Number(this.value) });
    });
    document.getElementById('speedModeGroup').addEventListener('click', (e) => {
      const b = e.target.closest('[data-speed-mode]');
      if (!b) return;
      document.querySelectorAll('#speedModeGroup .seg-btn').forEach((x) => x.classList.toggle('active', x === b));
      apiPost('/api/h2/speed_mode', { mode: Number(b.dataset.speedMode) });
    });
    document.getElementById('armSdkToggleBtn').addEventListener('click', () => {
      apiPost('/api/h2/arm_sdk', { enabled: !armSdkEnabled });
    });
    document.getElementById('linLimitSlider').addEventListener('input', function () {
      document.getElementById('linLimitVal').textContent = Number(this.value).toFixed(2);
      document.getElementById('joySpeedLbl').textContent = `${Number(this.value).toFixed(2)} m/s`;
    });
    document.getElementById('angLimitSlider').addEventListener('input', function () {
      document.getElementById('angLimitVal').textContent = Number(this.value).toFixed(2);
    });
    document.getElementById('stopMoveBtn').addEventListener('click', () => {
      stopAllTeleop();
      apiPost('/api/h2/velocity', { stop: true });
    });

    // Actions Tab: Arm Actions, Sport Tasks, Punch, BrainCo Hands
    document.getElementById('releaseArmQuickBtn').addEventListener('click', () => apiPost('/api/h2/arm_action', { action_id: 99 }));
    document.getElementById('armActionGrid').addEventListener('click', (e) => {
      const b = e.target.closest('[data-arm-action]');
      if (b) apiPost('/api/h2/arm_action', { action_id: Number(b.dataset.armAction) });
    });
    document.getElementById('sportArmTaskGrid').addEventListener('click', (e) => {
      const b = e.target.closest('[data-sport-task]');
      if (b) apiPost('/api/h2/arm_task', { task_id: Number(b.dataset.sportTask) });
    });
    document.getElementById('sendPunchBtn').addEventListener('click', () => {
      const vals = (document.getElementById('punchParamsInput').value || '')
        .split(',').map((s) => parseFloat(s.trim())).filter(Number.isFinite);
      apiPost('/api/h2/punch', { params: vals });
    });

    document.getElementById('handSideGroup').addEventListener('click', (e) => {
      const b = e.target.closest('[data-side]');
      if (!b) return;
      handSide = b.dataset.side;
      document.querySelectorAll('#handSideGroup .seg-btn').forEach((x) => x.classList.toggle('active', x === b));
    });
    document.getElementById('handSpeedSlider').addEventListener('input', function () {
      document.getElementById('handSpeedVal').textContent = Number(this.value).toFixed(1);
    });
    const getFingerPos = () => Array.from({ length: 6 }, (_, i) => Number(document.getElementById(`fingerSlider_${i}`).value) / 100);
    const setFingerPos = (arr) => arr.slice(0, 6).forEach((v, i) => {
      const pct = Math.round(Math.max(0, Math.min(1, Number(v))) * 100);
      document.getElementById(`fingerSlider_${i}`).value = pct;
      document.getElementById(`fingerVal_${i}`).textContent = `${pct}%`;
    });
    document.getElementById('handPresetGrid').addEventListener('click', (e) => {
      const b = e.target.closest('[data-hand-preset]');
      if (!b) return;
      const p = b.dataset.handPreset;
      if (catalog && catalog.hand_presets[p]) setFingerPos(catalog.hand_presets[p].positions);
      apiPost('/api/hands/command', { side: handSide, preset: p, speed: Number(document.getElementById('handSpeedSlider').value) });
    });
    document.getElementById('fingerSlidersList').addEventListener('input', (e) => {
      const s = e.target.closest('.finger-slider');
      if (!s) return;
      document.getElementById(`fingerVal_${s.dataset.idx}`).textContent = `${s.value}%`;
      if (handAutoSend) {
        clearTimeout(handSliderDebounce);
        handSliderDebounce = setTimeout(() => {
          apiPost('/api/hands/command', { side: handSide, positions: getFingerPos(), speed: Number(document.getElementById('handSpeedSlider').value) });
        }, 70);
      }
    });
    document.getElementById('handApplyBtn').addEventListener('click', () => {
      apiPost('/api/hands/command', { side: handSide, positions: getFingerPos(), speed: Number(document.getElementById('handSpeedSlider').value) });
    });
    document.getElementById('handAutoSendBtn').addEventListener('click', function () {
      handAutoSend = !handAutoSend;
      this.textContent = `Auto-Send: ${handAutoSend ? 'ON' : 'OFF'}`;
      this.classList.toggle('active', handAutoSend);
    });
    document.getElementById('handSyncBtn').addEventListener('click', () => {
      const h = latestPayload && latestPayload.status && latestPayload.status.hands;
      if (!h) return;
      const src = handSide === 'right' ? h.right : h.left;
      if (src && src.positions) setFingerPos(src.positions);
    });
    document.getElementById('handStartSvcBtn').addEventListener('click', () => apiPost('/api/hands/service', { action: 'start' }));
    document.getElementById('handStopSvcBtn').addEventListener('click', () => apiPost('/api/hands/service', { action: 'stop' }));

    // VUI & Sys Tab
    document.getElementById('ttsSendBtn').addEventListener('click', () => {
      apiPost('/api/h2/vui/tts', {
        text: document.getElementById('ttsTextInput').value,
        speaker_id: Number(document.getElementById('ttsSpeakerSelect').value),
      });
    });
    document.getElementById('ttsStopBtn').addEventListener('click', () => apiPost('/api/h2/vui/tts', { stop: true }));
    document.getElementById('vuiVolumeSlider').addEventListener('input', function () {
      document.getElementById('vuiVolumeVal').textContent = `${this.value}%`;
    });
    document.getElementById('vuiVolumeSlider').addEventListener('change', function () {
      apiPost('/api/h2/vui/volume', { volume: Number(this.value) });
    });
    document.getElementById('ledApplyBtn').addEventListener('click', () => {
      const hex = document.getElementById('ledColorPicker').value;
      apiPost('/api/h2/vui/led', {
        r: parseInt(hex.slice(1, 3), 16),
        g: parseInt(hex.slice(3, 5), 16),
        b: parseInt(hex.slice(5, 7), 16),
      });
    });
    document.getElementById('msCheckBtn').addEventListener('click', () => apiPost('/api/h2/motion_switcher', { action: 'check' }));
    document.getElementById('msAiBtn').addEventListener('click', () => apiPost('/api/h2/motion_switcher', { action: 'select', name: 'ai' }));
    document.getElementById('msNormalBtn').addEventListener('click', () => apiPost('/api/h2/motion_switcher', { action: 'select', name: 'normal' }));
    document.getElementById('msReleaseBtn').addEventListener('click', function () {
      withConfirm(this, 'ReleaseMode', () => apiPost('/api/h2/motion_switcher', { action: 'release', confirmed: true }));
    });
    document.getElementById('servicesTableBody').addEventListener('click', (e) => {
      const b = e.target.closest('[data-svc-name]');
      if (!b) return;
      const fire = () => apiPost('/api/h2/service', { name: b.dataset.svcName, switch: b.dataset.svcSw === 'true', confirmed: true });
      if (b.dataset.confirm === 'true') withConfirm(b, `Disable ${b.dataset.svcName}`, fire);
      else fire();
    });
    document.getElementById('rawSendBtn').addEventListener('click', async () => {
      const res = await apiPost('/api/h2/raw_api', {
        service: document.getElementById('rawSvcSelect').value,
        api_id: Number(document.getElementById('rawApiIdInput').value),
        parameter: document.getElementById('rawParamInput').value,
      });
      document.getElementById('rawReplyBox').textContent = JSON.stringify(res, null, 2);
    });
    document.getElementById('simFaultCard').addEventListener('click', (e) => {
      const b = e.target.closest('[data-fault]');
      if (b) apiPost('/api/sim/fault', { kind: b.dataset.fault });
    });

    // Motors Tab
    document.getElementById('colorModeGroup').addEventListener('click', (e) => {
      const b = e.target.closest('[data-cmode]');
      if (!b) return;
      setColorMode(b.dataset.cmode);
    });
    const toggleHeatmapBtn = document.getElementById('toggleHeatmapBtn');
    if (toggleHeatmapBtn) {
      toggleHeatmapBtn.addEventListener('click', () => {
        setColorMode(colorMode === 'real' ? 'avg' : 'real');
      });
    }
    document.getElementById('togglePoseBtn').addEventListener('click', function () {
      showPositions = !showPositions;
      this.textContent = `Pose: ${showPositions ? 'ON' : 'OFF'}`;
      this.classList.toggle('active', showPositions);
      if (!showPositions) resetAllJointPositions();
    });
    document.getElementById('toggleTiltBtn').addEventListener('click', function () {
      followPelvisTilt = !followPelvisTilt;
      this.textContent = `Tilt: ${followPelvisTilt ? 'ON' : 'OFF'}`;
      this.classList.toggle('active', followPelvisTilt);
    });
    document.getElementById('toggleWireBtn').addEventListener('click', function () {
      wireframeMode = !wireframeMode;
      this.classList.toggle('active', wireframeMode);
      Object.values(linkMeshes).forEach((m) => { if (m.material) m.material.wireframe = wireframeMode; });
    });
    document.getElementById('toggleAutoRotBtn').addEventListener('click', function () {
      controls.autoRotate = !controls.autoRotate;
      this.classList.toggle('active', controls.autoRotate);
      if (controls.autoRotate) {
        controls.target.copy(getRobotFraming().center);
        controls.update();
      }
    });
    document.getElementById('motorFilterRow').addEventListener('click', (e) => {
      const b = e.target.closest('[data-mgroup]');
      if (!b) return;
      activeGroupFilter = b.dataset.mgroup;
      document.querySelectorAll('#motorFilterRow .mini-chip').forEach((x) => x.classList.toggle('active', x === b));
      renderMotorList();
    });
    document.getElementById('motorList').addEventListener('click', (e) => {
      const row = e.target.closest('.motor-row');
      if (row) selectMotor(Number(row.dataset.motorId));
    });

    // Topics & Log Tabs
    document.getElementById('refreshTopicsBtn').addEventListener('click', refreshTopics);
    document.getElementById('topicFilterInput').addEventListener('input', refreshTopics);
    document.getElementById('logFilterGroup').addEventListener('click', (e) => {
      const b = e.target.closest('[data-lfilter]');
      if (!b) return;
      activeLogFilter = b.dataset.lfilter;
      document.querySelectorAll('#logFilterGroup .seg-btn').forEach((x) => x.classList.toggle('active', x === b));
      if (latestPayload && latestPayload.status) renderEventLog(latestPayload.status.events || []);
    });

    // Camera Popup
    const themeToggleBtn = document.getElementById('themeToggleBtn');
    if (themeToggleBtn) {
      themeToggleBtn.addEventListener('click', () => {
        const next = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
        applyTheme(next);
      });
    }
    const camPopup = document.getElementById('cameraPopup');
    const camImg = document.getElementById('cameraStreamImg');
    const camOverlay = document.getElementById('camOverlayMsg');
    const camOverlayText = document.getElementById('camOverlayText');
    const camMetaText = document.getElementById('camMetaText');
    const camLiveDot = document.getElementById('camLiveDot');
    const viewportEl = document.querySelector('section.viewport');
    const dockCamSlot = document.getElementById('dockCamSlot');
    const splitCamSlot = document.getElementById('splitCamSlot');
    let camInfoTimer = null;
    let camMode = 'dock';
    try {
      const savedCamMode = localStorage.getItem('h2_cam_mode');
      if (savedCamMode === 'dock' || savedCamMode === 'split' || savedCamMode === 'float') {
        camMode = savedCamMode;
      }
    } catch (_) {}

    function makeDraggable(popupEl, handleEl, storageKey, canDragFn) {
      if (!popupEl || !handleEl) return;
      if (storageKey) {
        try {
          const saved = JSON.parse(localStorage.getItem(storageKey) || 'null');
          if (saved && Number.isFinite(saved.left) && Number.isFinite(saved.top)) {
            popupEl.style.left = `${Math.max(8, Math.min(window.innerWidth - 160, saved.left))}px`;
            popupEl.style.top = `${Math.max(54, Math.min(window.innerHeight - 100, saved.top))}px`;
            popupEl.style.right = 'auto';
          }
        } catch (_) {}
      }
      let drag = null;
      handleEl.addEventListener('pointerdown', (e) => {
        if (canDragFn && !canDragFn()) return;
        if (e.target.closest('button, select, input, a')) return;
        const rect = popupEl.getBoundingClientRect();
        drag = { dx: e.clientX - rect.left, dy: e.clientY - rect.top };
        popupEl.style.right = 'auto';
        popupEl.style.left = `${rect.left}px`;
        popupEl.style.top = `${rect.top}px`;
        handleEl.setPointerCapture?.(e.pointerId);
        e.preventDefault();
      });
      handleEl.addEventListener('pointermove', (e) => {
        if (!drag) return;
        const maxX = Math.max(8, window.innerWidth - Math.min(popupEl.offsetWidth || 260, window.innerWidth - 16) - 8);
        const maxY = Math.max(54, window.innerHeight - 70);
        const nx = Math.max(8, Math.min(maxX, e.clientX - drag.dx));
        const ny = Math.max(54, Math.min(maxY, e.clientY - drag.dy));
        popupEl.style.left = `${nx}px`;
        popupEl.style.top = `${ny}px`;
      });
      const endDrag = () => {
        if (!drag) return;
        drag = null;
        if (storageKey) {
          try {
            const r = popupEl.getBoundingClientRect();
            localStorage.setItem(storageKey, JSON.stringify({ left: Math.round(r.left), top: Math.round(r.top) }));
          } catch (_) {}
        }
      };
      handleEl.addEventListener('pointerup', endDrag);
      handleEl.addEventListener('pointercancel', endDrag);
    }

    function applyCameraMode(mode) {
      if (mode !== 'dock' && mode !== 'split' && mode !== 'float') mode = 'dock';
      camMode = mode;
      try { localStorage.setItem('h2_cam_mode', mode); } catch (_) {}
      camPopup.setAttribute('data-cam-mode', mode);
      camPopup.querySelectorAll('.cam-mode-btn').forEach((b) => {
        b.classList.toggle('active', b.dataset.camMode === mode);
      });
      if (mode === 'dock' && dockCamSlot) {
        dockCamSlot.appendChild(camPopup);
      } else if (mode === 'split' && splitCamSlot) {
        splitCamSlot.appendChild(camPopup);
      } else {
        document.body.appendChild(camPopup);
      }
      if (viewportEl) {
        viewportEl.classList.toggle('cam-split', cameraOpen && mode === 'split');
      }
      requestAnimationFrame(() => resizeRenderer());
    }

    makeDraggable(camPopup, document.getElementById('cameraDragHandle'), 'h2_cam_float_pos', () => camMode === 'float');
    makeDraggable(document.getElementById('remotePopup'), document.getElementById('remoteDragHandle'), 'h2_rc_float_pos', () => true);

    camPopup.querySelectorAll('.cam-mode-btn').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        applyCameraMode(btn.dataset.camMode);
      });
    });
    applyCameraMode(camMode);

    const refreshCamMeta = async () => {
      try {
        const info = await fetch('/api/camera/info').then((r) => r.json());
        if (camLiveDot) {
          camLiveDot.classList.toggle('ok', !!info.available);
          camLiveDot.classList.toggle('warn', !info.available);
        }
        if (camMetaText) {
          if (info.available && info.width && info.height) {
            const fps = Number(info.fps || 0).toFixed(1);
            const src = info.source ? ` · ${info.source}` : '';
            camMetaText.textContent = `${info.width}×${info.height} · ${fps} fps${src}`;
          } else {
            camMetaText.textContent = info.error || 'Waiting...';
          }
        }
      } catch (_) {}
    };

    const stopCamMeta = () => {
      if (camInfoTimer) {
        clearInterval(camInfoTimer);
        camInfoTimer = null;
      }
    };

    const startCam = () => {
      if (cameraPaused) return;
      const fps = document.getElementById('camFpsSelect').value || '15';
      if (camOverlayText) camOverlayText.textContent = 'Connecting to head camera...';
      camOverlay.classList.remove('hidden');
      camImg.src = `/api/camera/stream?fps=${fps}&t=${Date.now()}`;
      refreshCamMeta();
      stopCamMeta();
      camInfoTimer = setInterval(refreshCamMeta, 1500);
    };
    camImg.addEventListener('load', () => camOverlay.classList.add('hidden'));
    camImg.addEventListener('error', () => {
      camOverlay.classList.remove('hidden');
      if (camOverlayText) camOverlayText.textContent = 'Camera stream unavailable (simulation or videohub offline).';
      if (camLiveDot) {
        camLiveDot.classList.remove('ok');
        camLiveDot.classList.add('warn');
      }
    });
    document.getElementById('cameraToggleBtn').addEventListener('click', () => {
      cameraOpen = !cameraOpen;
      camPopup.classList.toggle('open', cameraOpen);
      document.getElementById('cameraToggleBtn').classList.toggle('active', cameraOpen);
      applyCameraMode(camMode);
      if (cameraOpen) startCam();
      else {
        stopCamMeta();
        camImg.removeAttribute('src');
      }
    });
    document.getElementById('camCloseBtn').addEventListener('click', () => {
      cameraOpen = false;
      camPopup.classList.remove('open');
      document.getElementById('cameraToggleBtn').classList.remove('active');
      applyCameraMode(camMode);
      stopCamMeta();
      camImg.removeAttribute('src');
    });
    document.getElementById('camPauseBtn').addEventListener('click', function () {
      cameraPaused = !cameraPaused;
      this.textContent = cameraPaused ? 'Resume' : 'Pause';
      if (cameraPaused) {
        stopCamMeta();
        camImg.removeAttribute('src');
      } else startCam();
    });
    document.getElementById('camFpsSelect').addEventListener('change', () => { if (cameraOpen && !cameraPaused) startCam(); });
    document.getElementById('camSnapshotBtn').addEventListener('click', () => { window.open('/api/camera/snapshot?download=1', '_blank'); });
    document.getElementById('camFullscreenBtn').addEventListener('click', () => {
      const stage = document.getElementById('camStage');
      if (document.fullscreenElement) document.exitFullscreen();
      else stage.requestFullscreen?.();
    });

    // Virtual RC Popup
    const rcPopup = document.getElementById('remotePopup');
    document.getElementById('remoteToggleBtn').addEventListener('click', () => {
      remoteOpen = !remoteOpen;
      rcPopup.classList.toggle('open', remoteOpen);
      document.getElementById('remoteToggleBtn').classList.toggle('active', remoteOpen);
    });
    document.getElementById('rcCloseBtn').addEventListener('click', () => {
      remoteOpen = false;
      rcPopup.classList.remove('open');
      document.getElementById('remoteToggleBtn').classList.remove('active');
    });

    // Virtual RC dual sticks & raw keys inside popup
    const rcSticks = { lx: 0, ly: 0, rx: 0, ry: 0 };
    let rcStickTimer = null;
    const emitRcSticks = () => {
      document.getElementById('rcLeftReadout').textContent = `lx: ${rcSticks.lx.toFixed(2)} · ly: ${rcSticks.ly.toFixed(2)}`;
      document.getElementById('rcRightReadout').textContent = `rx: ${rcSticks.rx.toFixed(2)} · ry: ${rcSticks.ry.toFixed(2)}`;
      if (socket && socket.connected) socket.emit('rc_sticks', rcSticks);
      else apiPost('/api/remote/sticks', rcSticks);
    };
    const bindRcPad = (padId, knobId, ax, ay) => {
      const pad = document.getElementById(padId);
      const knob = document.getElementById(knobId);
      let ptr = null;
      const move = (e) => {
        const r = pad.getBoundingClientRect();
        const maxR = r.width / 2 - 22;
        let dx = e.clientX - (r.left + r.width / 2);
        let dy = e.clientY - (r.top + r.height / 2);
        const d = Math.hypot(dx, dy);
        if (d > maxR && d > 0) { dx = (dx / d) * maxR; dy = (dy / d) * maxR; }
        knob.style.transform = `translate(${dx}px, ${dy}px)`;
        const sc = Number(document.getElementById('rcStickScaleSlider').value || 50) / 100;
        rcSticks[ax] = Number(((dx / maxR) * sc).toFixed(2));
        rcSticks[ay] = Number(((-dy / maxR) * sc).toFixed(2));
        if (!rcStickTimer) { emitRcSticks(); rcStickTimer = setInterval(emitRcSticks, 60); }
      };
      const end = () => {
        ptr = null;
        knob.style.transform = 'translate(0px, 0px)';
        rcSticks[ax] = 0; rcSticks[ay] = 0;
        if (Object.values(rcSticks).every((v) => Math.abs(v) < 1e-3) && rcStickTimer) {
          clearInterval(rcStickTimer);
          rcStickTimer = null;
        }
        emitRcSticks();
      };
      pad.addEventListener('pointerdown', (e) => { ptr = e.pointerId; pad.setPointerCapture(e.pointerId); move(e); });
      pad.addEventListener('pointermove', (e) => { if (ptr === e.pointerId) move(e); });
      pad.addEventListener('pointerup', (e) => { if (ptr === e.pointerId) end(); });
      pad.addEventListener('pointercancel', (e) => { if (ptr === e.pointerId) end(); });
    };
    bindRcPad('rcLeftPad', 'rcLeftKnob', 'lx', 'ly');
    bindRcPad('rcRightPad', 'rcRightKnob', 'rx', 'ry');
    document.getElementById('rcStickScaleSlider').addEventListener('input', function () {
      document.getElementById('rcStickScaleVal').textContent = `${this.value}%`;
    });
    document.getElementById('rcZeroSticksBtn').addEventListener('click', () => {
      rcSticks.lx = rcSticks.ly = rcSticks.rx = rcSticks.ry = 0;
      document.getElementById('rcLeftKnob').style.transform = 'translate(0px, 0px)';
      document.getElementById('rcRightKnob').style.transform = 'translate(0px, 0px)';
      if (rcStickTimer) { clearInterval(rcStickTimer); rcStickTimer = null; }
      emitRcSticks();
    });

    const latchedMods = new Set();
    const heldRaw = new Set();
    const syncRaw = () => {
      const keys = Array.from(new Set([...latchedMods, ...heldRaw]));
      if (socket && socket.connected) socket.emit('rc_raw', { keys });
      else apiPost('/api/remote/raw', { keys });
    };
    document.querySelectorAll('[data-raw-mod]').forEach((b) => {
      b.addEventListener('click', () => {
        const k = b.dataset.rawMod;
        if (latchedMods.has(k)) { latchedMods.delete(k); b.classList.remove('latched'); }
        else { latchedMods.add(k); b.classList.add('latched'); }
        syncRaw();
      });
    });
    document.querySelectorAll('[data-raw-hold]').forEach((b) => {
      const k = b.dataset.rawHold;
      b.addEventListener('pointerdown', (e) => { b.setPointerCapture(e.pointerId); heldRaw.add(k); b.classList.add('held'); syncRaw(); });
      const end = () => { if (heldRaw.delete(k)) { b.classList.remove('held'); syncRaw(); } };
      b.addEventListener('pointerup', end);
      b.addEventListener('pointercancel', end);
    });
    document.getElementById('rcRawClearBtn').addEventListener('click', () => {
      latchedMods.clear(); heldRaw.clear();
      document.querySelectorAll('.raw-key-btn').forEach((b) => b.classList.remove('latched', 'held'));
      syncRaw();
    });

    // Global Keyboard Controls & Safety Space E-Stop
    window.addEventListener('keydown', (e) => {
      if (e.target && ['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;
      if (e.code === 'Space') {
        e.preventDefault();
        stopAllTeleop();
        apiPost('/api/h2/estop', { reason: 'Spacebar E-Stop' });
        return;
      }
      if (e.key === 'Escape' && selectedMotorId !== null) {
        clearMotorSelection();
        return;
      }
      if (['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'ShiftLeft', 'ShiftRight'].includes(e.code)) {
        pressedKeys.add(e.code);
        const keyEl = document.querySelector(`.keys .key[data-k="${e.code}"]`);
        if (keyEl) keyEl.classList.add('on');
        if (!kbTimer) { stepKeyboardDrive(); kbTimer = setInterval(stepKeyboardDrive, 120); }
      } else if (e.key === 'c' || e.key === 'C') {
        document.getElementById('cameraToggleBtn').click();
      } else if (e.key === 'r' || e.key === 'R') {
        document.getElementById('remoteToggleBtn').click();
      }
    });
    window.addEventListener('keyup', (e) => {
      if (pressedKeys.delete(e.code)) {
        const keyEl = document.querySelector(`.keys .key[data-k="${e.code}"]`);
        if (keyEl) keyEl.classList.remove('on');
        stepKeyboardDrive();
      }
    });
    window.addEventListener('blur', stopAllTeleop);
    document.addEventListener('visibilitychange', () => { if (document.hidden) stopAllTeleop(); });

    initTouchDrivingJoystick();
  }

  // ------------------------------------------------------------------ Realtime Stream (Socket.IO + SSE)
  function startRealtimeStream() {
    const startSSE = () => {
      if (sseSource) sseSource.close();
      sseSource = new EventSource(runtimeCfg.sse_url || '/api/stream');
      sseSource.onmessage = (ev) => {
        try {
          handleTelemetryPayload(JSON.parse(ev.data));
        } catch (_) {}
      };
    };

    if (runtimeCfg.socketio_enabled && typeof window.io === 'function') {
      socket = window.io({ transports: ['websocket', 'polling'] });
      socket.on('motor_update', handleTelemetryPayload);
      socket.on('disconnect', () => {
        const dt = document.getElementById('ddsText');
        if (dt) dt.textContent = 'Reconnecting...';
      });
    } else {
      startSSE();
    }
  }

  // ------------------------------------------------------------------ Boot
  function animate() {
    requestAnimationFrame(animate);
    if (chaseCamera && robotRoot && camera && controls) {
      const { center, dist, yaw } = getRobotFraming();
      _chaseTarget.copy(center);
      _chasePos.set(
        center.x - Math.sin(yaw) * dist * 1.15,
        center.y + 0.65,
        center.z - Math.cos(yaw) * dist * 1.15
      );
      controls.target.lerp(_chaseTarget, 0.14);
      camera.position.lerp(_chasePos, 0.10);
    }
    if (controls) controls.update();
    if (renderer && scene && camera) renderer.render(scene, camera);
  }

  async function init() {
    let savedTheme = 'light';
    try { savedTheme = localStorage.getItem('h2_theme') || 'light'; } catch (_) {}
    initScene();
    applyTheme(savedTheme);
    const [cfg, cat] = await Promise.all([
      fetch('/api/config').then((r) => r.json()).catch(() => runtimeCfg),
      fetch('/api/catalog').then((r) => r.json()),
    ]);
    runtimeCfg = cfg;
    buildCatalogUI(cat);
    bindUIEvents();
    await loadRobotModel();
    animate();
    try {
      const initial = await fetch('/api/status').then((r) => r.json());
      handleTelemetryPayload(initial);
    } catch (_) {}
    if (!initialCameraFocused && !userMovedCamera) {
      setCameraPreset('reset');
    }
    startRealtimeStream();
  }

  init();
})();
