/**
 * ============================================================
 * BLACKHEAD SÜRÜ İHA — 3D GAZEBO FORMASYON & YKİ SİMÜLATÖRÜ
 * Three.js 3D Quadcopter Dynamics, Add/Remove UAVs, Takeoff/Land,
 * Triangle / Inverted-Triangle / Line / Arrow Formations & ArUco Landing
 * Author: Kadir Mercan
 * ============================================================
 */

(() => {
  'use strict';

  const MIN_DRONES = 2;
  const MAX_DRONES = 7;

  // Pad coordinates along Launch Apron (meters in Gazebo X, Z; +Z = North/Forward, +X = East/Right)
  const LAUNCH_PADS = [
    { x: 0,   z: -20 },
    { x: -6,  z: -20 },
    { x: 6,   z: -20 },
    { x: -12, z: -20 },
    { x: 12,  z: -20 },
    { x: -18, z: -20 },
    { x: 18,  z: -20 }
  ];

  const ARUCO_PAD = { x: 18, z: 14 };

  // Active Swarm State (Committed via GCS)
  const swarm = {
    state: 'DISARMED', // 'DISARMED' | 'ARMING' | 'AIRBORNE' | 'LANDING'
    armTimer: 0,
    center: { x: 0, z: 0 },        // Desired formation reference point on ground
    leaderPos: { x: 0, y: 0, z: -20 },
    formation: 'v_triangle',       // 'v_triangle' | 'inv_triangle' | 'line' | 'arrow'
    angleDeg: 60,
    spacing: 8.0,
    yawDeg: 0,
    targetAlt: 10.0,
    maxSpeed: 4.5,
    autoPatrol: false,
    patrolAngle: 0,
    arucoMissionActive: false,
    arucoTargetDroneId: -1,
    clickMode: 'waypoint'          // 'waypoint' | 'obstacle'
  };

  // Draft UI State (Previewed with 3D Ghost Rings before hitting SEND)
  const draft = {
    formation: 'v_triangle',
    angleDeg: 60,
    spacing: 8.0,
    yawDeg: 0,
    targetAlt: 10.0,
    maxSpeed: 4.5,
    dirty: false
  };

  // Three.js Globals
  let scene, camera, renderer, viewportEl, labelLayerEl;
  let waypointBeaconGroup, arucoConeMesh;
  const drones = [];
  const obstacles = [];
  const previewRings = [];
  const padMeshes = [];

  // Custom Smooth Gazebo Camera State (Start behind H0..H6 looking North +Z)
  const camCtrl = {
    mode: 'gazebo', // 'gazebo' | 'top' | 'follow'
    target: new THREE.Vector3(0, 3, -4),
    theta: Math.PI - 0.36, // Look from -Z toward +Z (North up-screen, H0 foreground)
    phi: 0.98,             // Polar angle from +Y (rad)
    radius: 44,
    isDragging: false,
    dragButton: 0,
    downX: 0,
    downY: 0,
    lastX: 0,
    lastY: 0,
    movedDist: 0
  };

  const keysPressed = {};
  const raycaster = new THREE.Raycaster();
  const groundPlaneMath = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

  // ─── 1. PROCEDURAL TEXTURES (HELIPAD & ARUCO MARKER) ─────────
  function createHelipadTexture(label, isLeader) {
    const c = document.createElement('canvas');
    c.width = 256;
    c.height = 256;
    const ctx = c.getContext('2d');

    ctx.fillStyle = '#151c27';
    ctx.fillRect(0, 0, 256, 256);

    const accent = isLeader ? '#f59e0b' : '#38bdf8';
    ctx.strokeStyle = accent;
    ctx.lineWidth = 10;
    ctx.strokeRect(10, 10, 236, 236);

    ctx.beginPath();
    ctx.arc(128, 128, 86, 0, Math.PI * 2);
    ctx.lineWidth = 7;
    ctx.stroke();

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 64px monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, 128, 130);

    const tex = new THREE.CanvasTexture(c);
    tex.anisotropy = 4;
    return tex;
  }

  function createArucoTexture() {
    const c = document.createElement('canvas');
    c.width = 256;
    c.height = 256;
    const ctx = c.getContext('2d');

    // White quiet zone
    ctx.fillStyle = '#f8fafc';
    ctx.fillRect(0, 0, 256, 256);

    // 6x6 ArUco grid (outer black border + 4x4 internal bits for ID 23)
    const bits = [
      [0, 0, 0, 0, 0, 0],
      [0, 1, 0, 1, 1, 0],
      [0, 0, 1, 0, 1, 0],
      [0, 1, 1, 0, 0, 0],
      [0, 1, 0, 1, 0, 0],
      [0, 0, 0, 0, 0, 0]
    ];
    const pad = 28;
    const cell = (256 - pad * 2) / 6;
    for (let r = 0; r < 6; r++) {
      for (let col = 0; col < 6; col++) {
        ctx.fillStyle = bits[r][col] ? '#f8fafc' : '#090d14';
        ctx.fillRect(pad + col * cell, pad + r * cell, cell + 0.6, cell + 0.6);
      }
    }

    ctx.strokeStyle = '#06b6d4';
    ctx.lineWidth = 6;
    ctx.strokeRect(6, 6, 244, 244);

    const tex = new THREE.CanvasTexture(c);
    tex.anisotropy = 4;
    return tex;
  }

  // ─── 2. BUILD 3D F450 PIXHAWK QUADCOPTER MODEL ───────────────
  function buildF450Mesh(id) {
    const root = new THREE.Group();
    const tiltGroup = new THREE.Group(); // Handles pitch/roll/yaw
    root.add(tiltGroup);

    const isLeader = id === 0;
    const armLen = 1.15;
    const armAngles = [
      Math.PI * 0.25,   // Front-Right (+X, +Z) -> RED
      -Math.PI * 0.25,  // Front-Left (-X, +Z)  -> RED
      Math.PI * 0.75,   // Rear-Right (+X, -Z)  -> DARK
      -Math.PI * 0.75   // Rear-Left (-X, -Z)   -> DARK
    ];

    const redMat = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.45, metalness: 0.2 });
    const blackMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.55, metalness: 0.35 });
    const frameMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.4, metalness: 0.5 });
    const propMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.3 });
    const blurMat = new THREE.MeshBasicMaterial({
      color: isLeader ? 0xfbbf24 : 0x38bdf8,
      transparent: true,
      opacity: 0.0,
      side: THREE.DoubleSide,
      depthWrite: false
    });

    // Center Plates + Pixhawk Cube + Blue Li-Po Battery + GPS Mast
    const bodyPlate = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.12, 0.68), frameMat);
    tiltGroup.add(bodyPlate);

    const pixhawk = new THREE.Mesh(
      new THREE.BoxGeometry(0.34, 0.14, 0.44),
      new THREE.MeshStandardMaterial({ color: isLeader ? 0xf59e0b : 0x334155, roughness: 0.35 })
    );
    pixhawk.position.y = 0.13;
    tiltGroup.add(pixhawk);

    const lipo = new THREE.Mesh(
      new THREE.BoxGeometry(0.32, 0.16, 0.52),
      new THREE.MeshStandardMaterial({ color: 0x2563eb, roughness: 0.4 })
    );
    lipo.position.y = -0.13;
    tiltGroup.add(lipo);

    // Nose Direction Cone Indicator (+Z is Forward)
    const noseArrow = new THREE.Mesh(
      new THREE.ConeGeometry(0.14, 0.36, 4),
      new THREE.MeshBasicMaterial({ color: isLeader ? 0xfbbf24 : 0x00c896 })
    );
    noseArrow.rotation.x = Math.PI / 2;
    noseArrow.position.set(0, 0.16, 0.52);
    tiltGroup.add(noseArrow);

    // GPS Mast & Puck
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.36, 8), blackMat);
    mast.position.set(-0.14, 0.26, -0.12);
    tiltGroup.add(mast);

    const gpsPuck = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.13, 0.05, 16), frameMat);
    gpsPuck.position.set(-0.14, 0.45, -0.12);
    tiltGroup.add(gpsPuck);

    const rotors = [];
    const blurDiscs = [];

    armAngles.forEach((ang, idx) => {
      const isFront = idx < 2;
      const armGroup = new THREE.Group();
      armGroup.rotation.y = ang;

      const armMesh = new THREE.Mesh(
        new THREE.BoxGeometry(0.11, 0.07, armLen),
        isFront ? redMat : blackMat
      );
      armMesh.position.z = armLen * 0.5;
      armGroup.add(armMesh);

      // Landing Leg
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.02, 0.36, 8), blackMat);
      leg.position.set(0, -0.19, armLen * 0.82);
      armGroup.add(leg);

      // Brushless Motor Can
      const motor = new THREE.Mesh(
        new THREE.CylinderGeometry(0.11, 0.11, 0.12, 12),
        new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.7, roughness: 0.25 })
      );
      motor.position.set(0, 0.08, armLen);
      armGroup.add(motor);

      // LED Tip
      const led = new THREE.Mesh(
        new THREE.SphereGeometry(0.055, 8, 8),
        new THREE.MeshBasicMaterial({ color: isFront ? 0xff4d4d : 0x00ff88 })
      );
      led.position.set(0, -0.02, armLen);
      armGroup.add(led);

      // Spinning Propeller Group
      const rotorHub = new THREE.Group();
      rotorHub.position.set(0, 0.16, armLen);

      const blade1 = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.015, 0.09), propMat);
      const blade2 = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.015, 0.92), propMat);
      rotorHub.add(blade1, blade2);

      const blurDisc = new THREE.Mesh(new THREE.CircleGeometry(0.47, 20), blurMat.clone());
      blurDisc.rotation.x = -Math.PI / 2;
      blurDisc.position.y = 0.01;
      rotorHub.add(blurDisc);

      armGroup.add(rotorHub);
      tiltGroup.add(armGroup);

      rotors.push({ hub: rotorHub, dir: idx % 2 === 0 ? 1 : -1 });
      blurDiscs.push(blurDisc);
    });

    // Ground Shadow Circle & Vertical Altitude Drop Line
    const shadowMesh = new THREE.Mesh(
      new THREE.CircleGeometry(0.95, 24),
      new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.42, depthWrite: false })
    );
    shadowMesh.rotation.x = -Math.PI / 2;
    shadowMesh.position.y = 0.02;
    scene.add(shadowMesh);

    const dropGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 0, 0)
    ]);
    const dropLine = new THREE.Line(
      dropGeo,
      new THREE.LineBasicMaterial({
        color: isLeader ? 0xf59e0b : 0x38bdf8,
        transparent: true,
        opacity: 0.45
      })
    );
    scene.add(dropLine);

    // Floating HTML Tag
    const tagEl = document.createElement('div');
    tagEl.className = `uav-tag-3d ${isLeader ? 'leader' : ''}`;
    labelLayerEl.appendChild(tagEl);

    scene.add(root);
    return { root, tiltGroup, rotors, blurDiscs, shadowMesh, dropLine, tagEl };
  }

  // ─── 3. FORMATION GEOMETRY SOLVER (LOCAL -> WORLD X, Z) ──────
  function computeFormationSlots(count, type, angleDeg, spacing, yawDeg, centerXZ, alt) {
    const slots = [];
    const halfRad = ((angleDeg * 0.5) * Math.PI) / 180;
    const yawRad = (yawDeg * Math.PI) / 180;
    const cosY = Math.cos(yawRad);
    const sinY = Math.sin(yawRad);

    for (let i = 0; i < count; i++) {
      let localFwd = 0;   // +Fwd along heading
      let localRight = 0; // +Right perpendicular to heading

      if (i > 0) {
        const rank = Math.ceil(i / 2);
        const side = i % 2 === 1 ? -1 : 1;

        if (type === 'v_triangle') {
          // Classic V / Triangle: Leader at front apex, wings sweep backward at angleDeg
          localFwd = -rank * spacing * Math.cos(halfRad);
          localRight = side * rank * spacing * Math.sin(halfRad);
        } else if (type === 'inv_triangle') {
          // Inverted Triangle (Ters Üçgen): Wings lead ahead, drone0 anchors rear vertex
          localFwd = rank * spacing * Math.cos(halfRad);
          localRight = side * rank * spacing * Math.sin(halfRad);
        } else if (type === 'line') {
          // Line Formation: Abreast / Echelon controlled by angleDeg (90° = pure side-by-side, smaller = angled line)
          const skewRad = ((angleDeg - 90) * Math.PI) / 180;
          localRight = side * rank * spacing * Math.cos(skewRad);
          localFwd = -rank * spacing * Math.sin(skewRad) * 0.5;
        } else if (type === 'arrow') {
          // Arrowhead / Diamond: 1 & 2 on wings, 3 directly behind leader completing diamond, 4+ outer arrow
          if (i === 1 || i === 2) {
            localFwd = -spacing * Math.cos(halfRad);
            localRight = side * spacing * Math.sin(halfRad);
          } else if (i === 3) {
            localFwd = -spacing * 1.75 * Math.cos(halfRad);
            localRight = 0;
          } else {
            const outerRank = Math.ceil((i - 1) / 2);
            localFwd = -outerRank * spacing * Math.cos(halfRad);
            localRight = side * outerRank * spacing * Math.sin(halfRad);
          }
        }
      }

      // Rotate local (localRight, localFwd) into Gazebo World (+Z = North 0°, +X = East 90°)
      const wx = centerXZ.x + localRight * cosY + localFwd * sinY;
      const wz = centerXZ.z - localRight * sinY + localFwd * cosY;

      slots.push({ x: wx, y: alt, z: wz, yaw: yawRad });
    }
    return slots;
  }

  // ─── 4. DRONE LIFECYCLE (ADD / REMOVE / UPDATE) ──────────────
  function createDroneObject(id) {
    const pad = LAUNCH_PADS[id];
    const visual = buildF450Mesh(id);
    const startAirborne = swarm.state === 'AIRBORNE';

    const d = {
      id,
      name: `drone${id}`,
      isLeader: id === 0,
      pos: new THREE.Vector3(pad.x, 0.36, pad.z),
      vel: new THREE.Vector3(0, 0, 0),
      yaw: 0,
      pitch: 0,
      roll: 0,
      propSpeed: startAirborne ? 28 : 0,
      individualState: startAirborne ? 'TAKING_OFF' : 'DISARMED',
      padX: pad.x,
      padZ: pad.z,
      visual
    };

    visual.root.position.copy(d.pos);
    return d;
  }

  window.addDrone = function () {
    if (drones.length >= MAX_DRONES) return;
    const newId = drones.length;
    const d = createDroneObject(newId);
    drones.push(d);
    updatePadHighlights();
    syncPreviewRings();
    renderRosterUI();
    logMesh('TX', `${d.name} sürüye eklendi (Kalkış Pedi H${newId}). Toplam: ${drones.length} İHA.`);
  };

  window.removeDrone = function () {
    if (drones.length <= MIN_DRONES) return;
    const removed = drones.pop();
    scene.remove(removed.visual.root);
    scene.remove(removed.visual.shadowMesh);
    scene.remove(removed.visual.dropLine);
    removed.visual.tagEl.remove();

    if (swarm.arucoTargetDroneId === removed.id) {
      swarm.arucoMissionActive = false;
      swarm.arucoTargetDroneId = -1;
      arucoConeMesh.visible = false;
    }

    updatePadHighlights();
    syncPreviewRings();
    renderRosterUI();
    logMesh('TX', `${removed.name} sürüden çıkarıldı. Aktif filo: ${drones.length} İHA.`);
  };

  // ─── 5. GCS FLIGHT & FORMATION COMMAND HANDLERS ──────────────
  window.commandTakeoff = function () {
    if (swarm.state === 'AIRBORNE' || swarm.state === 'ARMING') {
      logMesh('SYS', 'Sürü zaten arm edilmiş / uçuşta.');
      return;
    }
    swarm.arucoMissionActive = false;
    arucoConeMesh.visible = false;
    swarm.state = 'ARMING';
    swarm.armTimer = 0.9;
    drones.forEach(d => { d.individualState = 'ARMING'; });

    logMesh('TX', `CMD: ARM + TAKEOFF -> Hedef İrtifa: ${swarm.targetAlt.toFixed(1)}m | Pervaneler devirleniyor...`);
    updateTopBadges();
    renderRosterUI();
  };

  window.commandLand = function () {
    if (swarm.state === 'DISARMED') return;
    swarm.autoPatrol = false;
    swarm.arucoMissionActive = false;
    arucoConeMesh.visible = false;
    document.getElementById('btnPatrol').classList.remove('active');
    swarm.state = 'LANDING';
    drones.forEach(d => { d.individualState = 'LANDING'; });

    logMesh('TX', 'CMD: LAND -> Tüm İHA\'lar mevcut koordinatlarında alçalıyor...');
    updateTopBadges();
  };

  window.commandRTL = function () {
    swarm.autoPatrol = false;
    swarm.arucoMissionActive = false;
    arucoConeMesh.visible = false;
    document.getElementById('btnPatrol').classList.remove('active');

    if (swarm.state === 'DISARMED') {
      logMesh('SYS', 'Sürü zaten kalkış pedlerinde.');
      return;
    }
    swarm.center.x = 0;
    swarm.center.z = -20;
    waypointBeaconGroup.position.set(0, 0, -20);
    drones.forEach(d => { d.individualState = 'RTL'; });
    swarm.state = 'LANDING';
    logMesh('TX', 'CMD: RTL -> Tüm İHA\'lar H0..Hn başlangıç pedlerine dönüp iniyor.');
    updateTopBadges();
  };

  window.commandArucoLanding = function () {
    if (drones.length < 3) {
      logMesh('VIS', 'İşbirlikçi ArUco görevi için en az 3 İHA gerekir (+ Drone Ekle ile ekleyin).');
      return;
    }
    swarm.autoPatrol = false;
    document.getElementById('btnPatrol').classList.remove('active');

    // Move camera drones near ArUco pad and guide last follower to land on ArUco pad
    swarm.center.x = ARUCO_PAD.x - 4;
    swarm.center.z = ARUCO_PAD.z - 4;
    waypointBeaconGroup.position.set(ARUCO_PAD.x, 0, ARUCO_PAD.z);
    swarm.arucoMissionActive = true;
    swarm.arucoTargetDroneId = drones[drones.length - 1].id;

    if (swarm.state === 'DISARMED' || swarm.state === 'LANDING') {
      swarm.state = 'ARMING';
      swarm.armTimer = 0.8;
      drones.forEach(d => { d.individualState = 'ARMING'; });
    }

    logMesh('VIS', `GÖREV: drone0 & drone1 OpenCV ArUco (ID:23) taraması başlattı -> drone${swarm.arucoTargetDroneId} hedef pede yönlendiriliyor!`);
    updateTopBadges();
  };

  window.selectFormationDraft = function (type) {
    draft.formation = type;
    document.querySelectorAll('.form-card').forEach(btn => btn.classList.remove('active'));
    const activeBtn = document.getElementById(`form_${type}`);
    if (activeBtn) activeBtn.classList.add('active');
    markDraftChanged();
  };

  window.onDraftParamChange = function () {
    draft.angleDeg = Number(document.getElementById('inpAngle').value);
    draft.spacing = Number(document.getElementById('inpSpacing').value);
    draft.yawDeg = Number(document.getElementById('inpYaw').value);
    draft.targetAlt = Number(document.getElementById('inpAlt').value);
    draft.maxSpeed = Number(document.getElementById('inpSpeed').value);

    document.getElementById('lblAngle').textContent = `${draft.angleDeg}°`;
    document.getElementById('lblSpacing').textContent = `${draft.spacing.toFixed(1)} m`;
    document.getElementById('lblYaw').textContent = `${draft.yawDeg}°`;
    document.getElementById('lblAlt').textContent = `${draft.targetAlt.toFixed(1)} m`;
    document.getElementById('lblSpeed').textContent = `${draft.maxSpeed.toFixed(1)} m/s`;

    markDraftChanged();
  };

  function markDraftChanged() {
    draft.dirty = (
      draft.formation !== swarm.formation ||
      draft.angleDeg !== swarm.angleDeg ||
      draft.spacing !== swarm.spacing ||
      draft.yawDeg !== swarm.yawDeg ||
      draft.targetAlt !== swarm.targetAlt ||
      draft.maxSpeed !== swarm.maxSpeed
    );
    document.getElementById('pendingPreviewBanner').style.display = draft.dirty ? 'block' : 'none';
    document.getElementById('btnSendFormation').classList.toggle('pulse-ready', draft.dirty);
    syncPreviewRings();
  }

  window.sendFormationCommand = function () {
    swarm.formation = draft.formation;
    swarm.angleDeg = draft.angleDeg;
    swarm.spacing = draft.spacing;
    swarm.yawDeg = draft.yawDeg;
    swarm.targetAlt = draft.targetAlt;
    swarm.maxSpeed = draft.maxSpeed;
    swarm.arucoMissionActive = false;
    arucoConeMesh.visible = false;

    draft.dirty = false;
    document.getElementById('pendingPreviewBanner').style.display = 'none';
    document.getElementById('btnSendFormation').classList.remove('pulse-ready');

    const names = {
      v_triangle: 'ÜÇGEN (V)',
      inv_triangle: 'TERS ÜÇGEN',
      line: 'ÇİZGİ (LINE)',
      arrow: 'OKBAŞI / ELMAS'
    };

    if (swarm.state === 'DISARMED' || swarm.state === 'LANDING') {
      // Auto-arm & lift off straight into requested formation!
      swarm.state = 'ARMING';
      swarm.armTimer = 0.85;
      if (Math.hypot(swarm.center.x, swarm.center.z + 20) < 2) {
        swarm.center.x = 0;
        swarm.center.z = 0;
      }
      waypointBeaconGroup.position.set(swarm.center.x, 0, swarm.center.z);
      drones.forEach(d => { d.individualState = 'ARMING'; });
      logMesh('TX', `AUTO-ARM + FORMASYON -> Tip: ${names[swarm.formation]} | Açı: ${swarm.angleDeg}° | Aralık: ${swarm.spacing}m | İrtifa: ${swarm.targetAlt}m`);
      updateTopBadges();
    } else {
      drones.forEach(d => { d.individualState = 'AIRBORNE'; });
      logMesh('TX', `ESP-MESH PAKET -> FORMASYON: ${names[swarm.formation]} | Açı: ${swarm.angleDeg}° | Aralık: ${swarm.spacing}m | Yön: ${swarm.yawDeg}° | İrtifa: ${swarm.targetAlt}m`);
    }

    syncPreviewRings();
  };

  function getCameraBasisXZ() {
    const fwdX = -Math.sin(camCtrl.theta);
    const fwdZ = -Math.cos(camCtrl.theta);
    const rightX = Math.cos(camCtrl.theta);
    const rightZ = -Math.sin(camCtrl.theta);
    return { fwdX, fwdZ, rightX, rightZ };
  }

  window.nudgeSwarm = function (screenRightMeters, screenFwdMeters) {
    const { fwdX, fwdZ, rightX, rightZ } = getCameraBasisXZ();
    const dx = rightX * screenRightMeters + fwdX * screenFwdMeters;
    const dz = rightZ * screenRightMeters + fwdZ * screenFwdMeters;

    swarm.autoPatrol = false;
    document.getElementById('btnPatrol').classList.remove('active');
    swarm.center.x = THREE.MathUtils.clamp(swarm.center.x + dx, -42, 42);
    swarm.center.z = THREE.MathUtils.clamp(swarm.center.z + dz, -42, 42);
    waypointBeaconGroup.position.set(swarm.center.x, 0, swarm.center.z);

    if (swarm.state === 'DISARMED') {
      window.commandTakeoff();
    }
    logMesh('TX', `MOVE -> Hedef Merkez (X:${swarm.center.x.toFixed(1)}m, Z:${swarm.center.z.toFixed(1)}m)`);
    syncPreviewRings();
  };

  window.toggleAutoPatrol = function () {
    swarm.autoPatrol = !swarm.autoPatrol;
    document.getElementById('btnPatrol').classList.toggle('active', swarm.autoPatrol);
    if (swarm.autoPatrol && swarm.state === 'DISARMED') {
      window.commandTakeoff();
    }
    logMesh('SYS', swarm.autoPatrol ? 'Otonom daire devriye rotası başlatıldı.' : 'Otonom devriye durduruldu.');
  };

  // ─── 6. CAMERA PRESETS & CLICK MODES ─────────────────────────
  window.setCameraPreset = function (mode) {
    camCtrl.mode = mode;
    document.querySelectorAll('#camPersp, #camTop, #camFollow').forEach(b => b.classList.remove('active'));
    if (mode === 'gazebo') {
      document.getElementById('camPersp').classList.add('active');
      camCtrl.theta = Math.PI - 0.36;
      camCtrl.phi = 0.98;
      camCtrl.radius = 44;
      camCtrl.target.set(0, 3, -4);
    } else if (mode === 'top') {
      document.getElementById('camTop').classList.add('active');
      camCtrl.theta = Math.PI;
      camCtrl.phi = 0.06;
      camCtrl.radius = 68;
      camCtrl.target.set(0, 0, -2);
    } else if (mode === 'follow') {
      document.getElementById('camFollow').classList.add('active');
      camCtrl.radius = 28;
      camCtrl.phi = 1.05;
    }
  };

  window.setClickMode = function (mode) {
    swarm.clickMode = mode;
    document.getElementById('modeWaypoint').classList.toggle('mode-active', mode === 'waypoint');
    document.getElementById('modeObstacle').classList.toggle('mode-active', mode === 'obstacle');
  };

  window.clearObstacles = function () {
    while (obstacles.length > 0) {
      const obs = obstacles.pop();
      scene.remove(obs.mesh);
    }
    logMesh('SYS', 'Sahnedeki tüm engeller temizlendi.');
  };

  function toggleObstacleAt(x, z) {
    const existingIdx = obstacles.findIndex(o => Math.hypot(o.x - x, o.z - z) < 3.2);
    if (existingIdx >= 0) {
      const rem = obstacles.splice(existingIdx, 1)[0];
      scene.remove(rem.mesh);
      logMesh('SYS', 'Engel kaldırıldı.');
      return;
    }

    const group = new THREE.Group();
    const cyl = new THREE.Mesh(
      new THREE.CylinderGeometry(1.4, 1.6, 16, 20),
      new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.4, transparent: true, opacity: 0.85 })
    );
    cyl.position.y = 8;
    group.add(cyl);

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(4.2, 4.5, 32),
      new THREE.MeshBasicMaterial({ color: 0xef4444, side: THREE.DoubleSide, transparent: true, opacity: 0.45 })
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.y = 0.04;
    group.add(ring);

    group.position.set(x, 0, z);
    scene.add(group);
    obstacles.push({ x, z, radius: 2.0, mesh: group });
    logMesh('SYS', `Gazebo APF Engeli eklendi -> (X:${x.toFixed(1)}m, Z:${z.toFixed(1)}m)`);
  }

  // ─── 7. SCENE INITIALIZATION (GAZEBO ARENA) ──────────────────
  function initScene() {
    viewportEl = document.getElementById('gazeboViewport');
    labelLayerEl = document.createElement('div');
    labelLayerEl.className = 'uav-label-layer';
    viewportEl.appendChild(labelLayerEl);

    scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0c1118);
    scene.fog = new THREE.FogExp2(0x0c1118, 0.0068);

    camera = new THREE.PerspectiveCamera(50, viewportEl.clientWidth / viewportEl.clientHeight, 0.2, 300);

    renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(viewportEl.clientWidth, viewportEl.clientHeight);
    viewportEl.insertBefore(renderer.domElement, labelLayerEl);

    // Lighting
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.85);
    scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xffffff, 0.9);
    sun.position.set(25, 48, 20);
    scene.add(sun);

    // Ground Plane + Metric Dual Grid (100m x 100m)
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(120, 120),
      new THREE.MeshStandardMaterial({ color: 0x101722, roughness: 0.92, metalness: 0.05 })
    );
    ground.rotation.x = -Math.PI / 2;
    scene.add(ground);

    const fineGrid = new THREE.GridHelper(100, 50, 0x1e293b, 0x172030);
    fineGrid.position.y = 0.01;
    scene.add(fineGrid);

    const majorGrid = new THREE.GridHelper(100, 10, 0x3b82f6, 0x26354d);
    majorGrid.position.y = 0.018;
    scene.add(majorGrid);

    // Gazebo World Origin RGB Axes (+X East Red, +Y Up Blue, +Z North Green)
    const axesGroup = new THREE.Group();
    axesGroup.position.set(0, 0.05, 0);
    const makeAxis = (to, col) => new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), to]),
      new THREE.LineBasicMaterial({ color: col })
    );
    axesGroup.add(makeAxis(new THREE.Vector3(5, 0, 0), 0xef4444));
    axesGroup.add(makeAxis(new THREE.Vector3(0, 5, 0), 0x3b82f6));
    axesGroup.add(makeAxis(new THREE.Vector3(0, 0, 5), 0x10b981));
    scene.add(axesGroup);

    // Launch Helipads H0..H6 (Oriented upright when looking North +Z)
    LAUNCH_PADS.forEach((p, idx) => {
      const padMesh = new THREE.Mesh(
        new THREE.PlaneGeometry(3.4, 3.4),
        new THREE.MeshBasicMaterial({
          map: createHelipadTexture(`H${idx}`, idx === 0),
          transparent: true,
          opacity: idx < 3 ? 0.95 : 0.25
        })
      );
      padMesh.rotation.order = 'YXZ';
      padMesh.rotation.x = -Math.PI / 2;
      padMesh.rotation.z = Math.PI;
      padMesh.position.set(p.x, 0.03, p.z);
      scene.add(padMesh);
      padMeshes.push(padMesh);
    });

    // ArUco Fiducial Target Pad (ID: 23)
    const arucoPad = new THREE.Mesh(
      new THREE.PlaneGeometry(4.2, 4.2),
      new THREE.MeshBasicMaterial({ map: createArucoTexture() })
    );
    arucoPad.rotation.x = -Math.PI / 2;
    arucoPad.position.set(ARUCO_PAD.x, 0.035, ARUCO_PAD.z);
    scene.add(arucoPad);

    // Vision Scan Cone (Shown during ArUco Cooperative Landing)
    arucoConeMesh = new THREE.Mesh(
      new THREE.ConeGeometry(3.5, 10, 24, 1, true),
      new THREE.MeshBasicMaterial({
        color: 0x06b6d4,
        transparent: true,
        opacity: 0.18,
        side: THREE.DoubleSide,
        depthWrite: false
      })
    );
    arucoConeMesh.position.set(ARUCO_PAD.x, 5, ARUCO_PAD.z);
    arucoConeMesh.visible = false;
    scene.add(arucoConeMesh);

    // 3D Target Waypoint Beacon
    waypointBeaconGroup = new THREE.Group();
    const wpRing = new THREE.Mesh(
      new THREE.RingGeometry(1.1, 1.45, 32),
      new THREE.MeshBasicMaterial({ color: 0x00c896, side: THREE.DoubleSide })
    );
    wpRing.rotation.x = -Math.PI / 2;
    wpRing.position.y = 0.04;
    const wpBeam = new THREE.Mesh(
      new THREE.CylinderGeometry(0.08, 0.08, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0x00c896, transparent: true, opacity: 0.32 })
    );
    wpBeam.position.y = 6;
    waypointBeaconGroup.add(wpRing, wpBeam);
    waypointBeaconGroup.position.set(0, 0, 0);
    scene.add(waypointBeaconGroup);

    // Create Preview Slot Rings Pool (up to MAX_DRONES)
    for (let i = 0; i < MAX_DRONES; i++) {
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.65, 0.88, 24),
        new THREE.MeshBasicMaterial({
          color: i === 0 ? 0xfbbf24 : 0x34f5c5,
          side: THREE.DoubleSide,
          transparent: true,
          opacity: 0.55
        })
      );
      ring.rotation.x = -Math.PI / 2;
      scene.add(ring);
      previewRings.push(ring);
    }

    // Spawn Default 3 Drones (drone0, drone1, drone2) on H0, H1, H2
    for (let i = 0; i < 3; i++) {
      drones.push(createDroneObject(i));
    }

    bindViewportEvents();
    updatePadHighlights();
    syncPreviewRings();
    updateTopBadges();
    renderRosterUI();

    logMesh('SYS', '3D Gazebo Sürü Ortamı hazır. Başlamak için "ARM + KALKIŞ" veya "FORMASYON KOMUTU GÖNDER" butonuna basın.');
  }

  function updatePadHighlights() {
    padMeshes.forEach((m, idx) => {
      m.material.opacity = idx < drones.length ? 0.95 : 0.22;
    });
    document.getElementById('btnAddDrone').disabled = drones.length >= MAX_DRONES;
    document.getElementById('btnRemoveDrone').disabled = drones.length <= MIN_DRONES;
    document.getElementById('droneCountBadge').textContent = `${drones.length} İHA`;
  }

  function syncPreviewRings() {
    const useDraft = draft.dirty;
    const slots = computeFormationSlots(
      drones.length,
      useDraft ? draft.formation : swarm.formation,
      useDraft ? draft.angleDeg : swarm.angleDeg,
      useDraft ? draft.spacing : swarm.spacing,
      useDraft ? draft.yawDeg : swarm.yawDeg,
      swarm.center,
      useDraft ? draft.targetAlt : swarm.targetAlt
    );

    previewRings.forEach((ring, idx) => {
      if (idx < slots.length) {
        ring.visible = true;
        ring.position.set(slots[idx].x, slots[idx].y, slots[idx].z);
        ring.material.color.setHex(useDraft ? 0xf59e0b : (idx === 0 ? 0xfbbf24 : 0x00c896));
        ring.material.opacity = useDraft ? 0.85 : 0.35;
      } else {
        ring.visible = false;
      }
    });
  }

  // ─── 8. MOUSE / CAMERA / RAYCAST & KEYBOARD INPUT ────────────
  function bindViewportEvents() {
    const dom = renderer.domElement;
    dom.addEventListener('contextmenu', e => e.preventDefault());

    dom.addEventListener('pointerdown', e => {
      camCtrl.isDragging = true;
      camCtrl.dragButton = e.button;
      camCtrl.downX = e.clientX;
      camCtrl.downY = e.clientY;
      camCtrl.lastX = e.clientX;
      camCtrl.lastY = e.clientY;
      camCtrl.movedDist = 0;
    });

    window.addEventListener('pointermove', e => {
      if (!camCtrl.isDragging) return;
      const dx = e.clientX - camCtrl.lastX;
      const dy = e.clientY - camCtrl.lastY;
      camCtrl.lastX = e.clientX;
      camCtrl.lastY = e.clientY;
      camCtrl.movedDist += Math.hypot(dx, dy);

      if (camCtrl.dragButton === 0 && !e.shiftKey) {
        if (camCtrl.mode === 'top') camCtrl.mode = 'gazebo';
        camCtrl.theta -= dx * 0.007;
        camCtrl.phi = THREE.MathUtils.clamp(camCtrl.phi - dy * 0.007, 0.08, 1.46);
      } else {
        // Right drag or Shift+Left drag = Pan target on XZ plane
        const panScale = camCtrl.radius * 0.0016;
        const rightX = Math.cos(camCtrl.theta);
        const rightZ = -Math.sin(camCtrl.theta);
        const fwdX = -Math.sin(camCtrl.theta);
        const fwdZ = -Math.cos(camCtrl.theta);

        camCtrl.target.x -= (dx * rightX - dy * fwdX) * panScale;
        camCtrl.target.z -= (dx * rightZ - dy * fwdZ) * panScale;
      }
    });

    window.addEventListener('pointerup', e => {
      if (!camCtrl.isDragging) return;
      camCtrl.isDragging = false;

      // Short left click on ground = Waypoint or Obstacle!
      if (e.button === 0 && camCtrl.movedDist < 6 && e.target === dom) {
        const rect = dom.getBoundingClientRect();
        const ndc = new THREE.Vector2(
          ((e.clientX - rect.left) / rect.width) * 2 - 1,
          -((e.clientY - rect.top) / rect.height) * 2 + 1
        );
        raycaster.setFromCamera(ndc, camera);
        const hit = new THREE.Vector3();
        if (raycaster.ray.intersectPlane(groundPlaneMath, hit)) {
          const gx = THREE.MathUtils.clamp(hit.x, -45, 45);
          const gz = THREE.MathUtils.clamp(hit.z, -45, 45);

          if (swarm.clickMode === 'obstacle') {
            toggleObstacleAt(gx, gz);
          } else {
            swarm.autoPatrol = false;
            swarm.arucoMissionActive = false;
            arucoConeMesh.visible = false;
            document.getElementById('btnPatrol').classList.remove('active');
            swarm.center.x = gx;
            swarm.center.z = gz;
            waypointBeaconGroup.position.set(gx, 0, gz);
            syncPreviewRings();

            if (swarm.state === 'AIRBORNE') {
              logMesh('TX', `HARİTA WP -> Yeni hedef nokta (X:${gx.toFixed(1)}m, Z:${gz.toFixed(1)}m) sürüye iletildi.`);
            } else {
              logMesh('SYS', `Hedef WP seçildi (X:${gx.toFixed(1)}m, Z:${gz.toFixed(1)}m). Uçuş için ARM + KALKIŞ'a basın.`);
            }
          }
        }
      }
    });

    dom.addEventListener('wheel', e => {
      e.preventDefault();
      camCtrl.radius = THREE.MathUtils.clamp(camCtrl.radius + e.deltaY * 0.04, 12, 110);
    }, { passive: false });

    window.addEventListener('keydown', e => {
      keysPressed[e.key.toLowerCase()] = true;
    });
    window.addEventListener('keyup', e => {
      keysPressed[e.key.toLowerCase()] = false;
    });

    window.addEventListener('resize', () => {
      if (!viewportEl || !renderer) return;
      camera.aspect = viewportEl.clientWidth / viewportEl.clientHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(viewportEl.clientWidth, viewportEl.clientHeight);
    });
  }

  // ─── 9. PHYSICS, 3D APF AVOIDANCE & PROP ANIMATION LOOP ──────
  function stepPhysics(dt) {
    // Camera-Relative Keyboard WASD / Arrow Manual Swarm Control
    let screenFwd = 0;
    let screenRight = 0;
    if (keysPressed['w'] || keysPressed['arrowup']) screenFwd += 1;
    if (keysPressed['s'] || keysPressed['arrowdown']) screenFwd -= 1;
    if (keysPressed['d'] || keysPressed['arrowright']) screenRight += 1;
    if (keysPressed['a'] || keysPressed['arrowleft']) screenRight -= 1;

    if ((screenFwd !== 0 || screenRight !== 0) && swarm.state === 'AIRBORNE') {
      swarm.autoPatrol = false;
      document.getElementById('btnPatrol').classList.remove('active');
      const { fwdX, fwdZ, rightX, rightZ } = getCameraBasisXZ();
      const spd = swarm.maxSpeed * dt * 1.6;
      const len = Math.hypot(screenFwd, screenRight);
      const nf = screenFwd / len;
      const nr = screenRight / len;
      swarm.center.x = THREE.MathUtils.clamp(swarm.center.x + (rightX * nr + fwdX * nf) * spd, -44, 44);
      swarm.center.z = THREE.MathUtils.clamp(swarm.center.z + (rightZ * nr + fwdZ * nf) * spd, -44, 44);
      waypointBeaconGroup.position.set(swarm.center.x, 0, swarm.center.z);
      syncPreviewRings();
    }

    // Autonomous Orbit Patrol
    if (swarm.autoPatrol && swarm.state === 'AIRBORNE') {
      swarm.patrolAngle += dt * (swarm.maxSpeed / 22);
      const r = 18;
      swarm.center.x = Math.cos(swarm.patrolAngle) * r;
      swarm.center.z = Math.sin(swarm.patrolAngle) * r;
      swarm.yawDeg = (((Math.atan2(-Math.sin(swarm.patrolAngle), Math.cos(swarm.patrolAngle)) * 180) / Math.PI) + 360) % 360;
      waypointBeaconGroup.position.set(swarm.center.x, 0, swarm.center.z);
      syncPreviewRings();
    }

    // Arming Spool-up Timer
    if (swarm.state === 'ARMING') {
      swarm.armTimer -= dt;
      if (swarm.armTimer <= 0) {
        swarm.state = 'AIRBORNE';
        if (Math.hypot(swarm.center.x, swarm.center.z + 20) < 1.5) {
          swarm.center.x = 0;
          swarm.center.z = 0;
          waypointBeaconGroup.position.set(0, 0, 0);
          syncPreviewRings();
        }
        drones.forEach(d => { d.individualState = 'AIRBORNE'; });
        logMesh('SYS', 'Kalkış tamamlanıyor -> Sürü GUIDED formasyon kontrolünde.');
        updateTopBadges();
      }
    }

    const activeSlots = computeFormationSlots(
      drones.length,
      swarm.formation,
      swarm.angleDeg,
      swarm.spacing,
      swarm.yawDeg,
      swarm.center,
      swarm.targetAlt
    );

    let allLanded = true;
    arucoConeMesh.visible = swarm.arucoMissionActive && swarm.state === 'AIRBORNE';

    drones.forEach((d, idx) => {
      let target = new THREE.Vector3(d.pos.x, 0.36, d.pos.z);
      let desiredYaw = (swarm.yawDeg * Math.PI) / 180;
      let shouldSpinProps = false;

      if (swarm.state === 'ARMING') {
        shouldSpinProps = true;
        allLanded = false;
      } else if (swarm.state === 'AIRBORNE') {
        shouldSpinProps = true;
        allLanded = false;

        if (swarm.arucoMissionActive && d.id === swarm.arucoTargetDroneId) {
          // Guided 3rd/last UAV descends onto ArUco Marker!
          const horizErr = Math.hypot(ARUCO_PAD.x - d.pos.x, ARUCO_PAD.z - d.pos.z);
          const descendAlt = horizErr < 1.4 ? 0.36 : swarm.targetAlt * 0.75;
          target.set(ARUCO_PAD.x, descendAlt, ARUCO_PAD.z);
          if (horizErr < 0.35 && d.pos.y < 0.48) {
            d.individualState = 'ARUCO_LANDED';
            shouldSpinProps = false;
          } else {
            d.individualState = 'ARUCO_DESCEND';
          }
        } else {
          const slot = activeSlots[idx] || activeSlots[0];
          target.set(slot.x, slot.y, slot.z);
          d.individualState = 'AIRBORNE';
        }
      } else if (swarm.state === 'LANDING') {
        if (d.individualState === 'RTL') {
          const padErr = Math.hypot(d.padX - d.pos.x, d.padZ - d.pos.z);
          target.set(d.padX, padErr < 1.2 ? 0.36 : Math.max(d.pos.y, 6.0), d.padZ);
        } else {
          target.set(d.pos.x, 0.36, d.pos.z);
        }

        if (d.pos.y > 0.45 || Math.hypot(target.x - d.pos.x, target.z - d.pos.z) > 0.4) {
          shouldSpinProps = true;
          allLanded = false;
        } else {
          d.pos.y = 0.36;
          d.vel.set(0, 0, 0);
          d.individualState = 'DISARMED';
          shouldSpinProps = false;
        }
      }

      // Propeller RPM Spool Up / Down
      const targetRpm = shouldSpinProps ? 32 : 0;
      d.propSpeed += (targetRpm - d.propSpeed) * Math.min(1, dt * 5.5);

      // 3D Steering + APF Obstacle & Inter-UAV Repulsion when airborne
      if (shouldSpinProps && swarm.state !== 'ARMING') {
        const toTarget = target.clone().sub(d.pos);
        const dist = toTarget.length();
        const desiredVel = new THREE.Vector3();

        if (dist > 0.05) {
          const speedCap = d.isLeader ? swarm.maxSpeed : swarm.maxSpeed * 1.22;
          const mag = Math.min(dist * 1.55, speedCap);
          desiredVel.copy(toTarget).normalize().multiplyScalar(mag);
        }

        // APF Repulsion against Obstacles & Neighboring Drones (Horizontal XZ)
        if (d.pos.y > 1.5) {
          obstacles.forEach(obs => {
            const dx = d.pos.x - obs.x;
            const dz = d.pos.z - obs.z;
            const dObs = Math.hypot(dx, dz) - obs.radius;
            if (dObs < 6.5 && dObs > 0.1) {
              const rep = ((6.5 - dObs) / 6.5) * 7.5;
              desiredVel.x += (dx / (dObs + obs.radius)) * rep;
              desiredVel.z += (dz / (dObs + obs.radius)) * rep;
            }
          });

          drones.forEach(other => {
            if (other.id === d.id || other.pos.y < 1.2) return;
            const dx = d.pos.x - other.pos.x;
            const dz = d.pos.z - other.pos.z;
            const dPeer = Math.hypot(dx, dz);
            if (dPeer < 2.8 && dPeer > 0.05) {
              const push = ((2.8 - dPeer) / 2.8) * 5.0;
              desiredVel.x += (dx / dPeer) * push;
              desiredVel.z += (dz / dPeer) * push;
            }
          });
        }

        const accel = desiredVel.clone().sub(d.vel);
        d.vel.addScaledVector(accel, Math.min(1, dt * 4.2));
        d.pos.addScaledVector(d.vel, dt);
        d.pos.y = Math.max(0.36, d.pos.y);

        // Face velocity direction when moving fast, otherwise align to formation Yaw
        const horizSpd = Math.hypot(d.vel.x, d.vel.z);
        if (horizSpd > 0.9) {
          desiredYaw = Math.atan2(d.vel.x, d.vel.z);
        }

        // Smooth Yaw wrap
        let yawDiff = desiredYaw - d.yaw;
        while (yawDiff > Math.PI) yawDiff -= Math.PI * 2;
        while (yawDiff < -Math.PI) yawDiff += Math.PI * 2;
        d.yaw += yawDiff * Math.min(1, dt * 4.5);

        // Realistic Quadcopter Pitch & Roll Tilt into local velocity/acceleration
        const cosY = Math.cos(d.yaw);
        const sinY = Math.sin(d.yaw);
        const localVelFwd = d.vel.x * sinY + d.vel.z * cosY;
        const localVelRight = d.vel.x * cosY - d.vel.z * sinY;

        const targetPitch = THREE.MathUtils.clamp(localVelFwd * 0.055, -0.32, 0.32);
        const targetRoll = THREE.MathUtils.clamp(-localVelRight * 0.055, -0.32, 0.32);
        d.pitch += (targetPitch - d.pitch) * Math.min(1, dt * 7);
        d.roll += (targetRoll - d.roll) * Math.min(1, dt * 7);
      } else {
        d.pitch *= 0.85;
        d.roll *= 0.85;
      }

      // Apply Transform to 3D Model
      const hoverBob = d.pos.y > 1.0 ? Math.sin(performance.now() * 0.004 + d.id * 1.7) * 0.06 : 0;
      d.visual.root.position.set(d.pos.x, d.pos.y + hoverBob, d.pos.z);
      d.visual.tiltGroup.rotation.order = 'YXZ';
      d.visual.tiltGroup.rotation.set(d.pitch, d.yaw, d.roll);

      // Spin Propellers & Motion Blur Discs
      const blurAlpha = THREE.MathUtils.clamp((d.propSpeed - 6) / 26, 0, 0.36);
      d.visual.rotors.forEach(r => {
        r.hub.rotation.y += r.dir * d.propSpeed * dt;
      });
      d.visual.blurDiscs.forEach(bd => {
        bd.material.opacity = blurAlpha;
      });

      // Update Shadow & Altitude Drop-Line
      const shadowScale = THREE.MathUtils.clamp(1.0 - d.pos.y * 0.025, 0.45, 1.0);
      d.visual.shadowMesh.position.set(d.pos.x, 0.025, d.pos.z);
      d.visual.shadowMesh.scale.setScalar(shadowScale);

      const posAttr = d.visual.dropLine.geometry.attributes.position;
      posAttr.setXYZ(0, d.pos.x, 0.03, d.pos.z);
      posAttr.setXYZ(1, d.pos.x, d.pos.y, d.pos.z);
      posAttr.needsUpdate = true;
      d.visual.dropLine.visible = d.pos.y > 0.6;
    });

    if (swarm.state === 'LANDING' && allLanded) {
      swarm.state = 'DISARMED';
      logMesh('SYS', 'Tüm İHA\'lar yere indi -> Motorlar DISARM edildi.');
      updateTopBadges();
    }
  }

  // ─── 10. CAMERA, 3D LABELS & UI REFRESH ──────────────────────
  function updateCameraAndLabels() {
    if (camCtrl.mode === 'follow' && drones[0]) {
      camCtrl.target.lerp(drones[0].pos, 0.08);
    }

    const sinPhi = Math.sin(camCtrl.phi);
    const camX = camCtrl.target.x + camCtrl.radius * sinPhi * Math.sin(camCtrl.theta);
    const camY = camCtrl.target.y + camCtrl.radius * Math.cos(camCtrl.phi);
    const camZ = camCtrl.target.z + camCtrl.radius * sinPhi * Math.cos(camCtrl.theta);

    camera.position.set(camX, Math.max(1.2, camY), camZ);
    camera.lookAt(camCtrl.target);

    // Project 3D Drone Labels onto Viewport
    const w = viewportEl.clientWidth;
    const h = viewportEl.clientHeight;
    const proj = new THREE.Vector3();

    drones.forEach(d => {
      proj.set(d.pos.x, d.pos.y + 1.05, d.pos.z).project(camera);
      if (proj.z > 1) {
        d.visual.tagEl.style.display = 'none';
        return;
      }
      const sx = (proj.x * 0.5 + 0.5) * w;
      const sy = (-proj.y * 0.5 + 0.5) * h;
      d.visual.tagEl.style.display = 'block';
      d.visual.tagEl.style.left = `${sx}px`;
      d.visual.tagEl.style.top = `${sy}px`;
      const altMeters = Math.max(0, d.pos.y - 0.36);
      d.visual.tagEl.textContent = `${d.name}${d.isLeader ? ' [LİDER]' : ''} • ${altMeters.toFixed(1)}m`;
    });
  }

  function updateTopBadges() {
    const dot = document.getElementById('stateDot');
    const txt = document.getElementById('swarmStateBadge');
    dot.className = 'chip-dot';

    if (swarm.state === 'DISARMED') {
      txt.textContent = 'YERDE • DISARMED';
    } else if (swarm.state === 'ARMING') {
      dot.classList.add('armed');
      txt.textContent = 'ARM EDİLDİ • PERVANE DEVİR';
    } else if (swarm.state === 'AIRBORNE') {
      dot.classList.add('flying');
      txt.textContent = swarm.arucoMissionActive ? 'ARUCO HEDEF İNİŞİ' : 'HAVADA • GUIDED';
    } else if (swarm.state === 'LANDING') {
      dot.classList.add('armed');
      txt.textContent = 'İNİŞTE • LANDING';
    }
  }

  function renderRosterUI() {
    const box = document.getElementById('droneRoster');
    if (!box) return;
    box.innerHTML = '';

    drones.forEach(d => {
      const alt = Math.max(0, d.pos.y - 0.36).toFixed(1);
      let stLabel = 'YERDE';
      let stCls = '';
      if (d.individualState === 'ARMING') { stLabel = 'ARM'; stCls = 'arm'; }
      else if (d.individualState === 'AIRBORNE') { stLabel = 'UÇUŞTA'; stCls = 'air'; }
      else if (d.individualState === 'ARUCO_DESCEND') { stLabel = 'ARUCO İNİŞ'; stCls = 'arm'; }
      else if (d.individualState === 'ARUCO_LANDED') { stLabel = 'HEDEFTE'; stCls = 'air'; }
      else if (d.individualState === 'LANDING' || d.individualState === 'RTL') { stLabel = 'İNİYOR'; stCls = 'arm'; }

      const row = document.createElement('div');
      row.className = 'roster-row';
      row.innerHTML = `
        <span class="roster-id ${d.isLeader ? 'leader' : ''}">${d.name}</span>
        <span class="roster-role">${d.isLeader ? 'LİDER' : `TAKİPÇİ #${d.id}`}</span>
        <span class="roster-alt">${alt}m</span>
        <span class="roster-state ${stCls}">${stLabel}</span>
      `;
      box.appendChild(row);
    });
  }

  function logMesh(kind, msg) {
    const box = document.getElementById('meshLogBox');
    if (!box) return;
    const now = new Date();
    const ts = `${String(now.getHours()).padStart(2, '0')}:${String(now.getMinutes()).padStart(2, '0')}:${String(now.getSeconds()).padStart(2, '0')}`;
    const div = document.createElement('div');
    div.className = 'log-entry';
    const cls = kind === 'TX' ? 'log-tx' : (kind === 'VIS' ? 'log-vis' : 'log-sys');
    div.innerHTML = `<span class="log-ts">[${ts}]</span><span class="${cls}">[${kind}]</span> ${msg}`;
    box.appendChild(div);
    if (box.children.length > 40) box.removeChild(box.firstChild);
    box.scrollTop = box.scrollHeight;
  }

  window.clearMeshLog = function () {
    const box = document.getElementById('meshLogBox');
    if (box) box.innerHTML = '';
  };

  // ─── 11. MAIN ANIMATION LOOP ─────────────────────────────────
  let lastT = performance.now();
  let frames = 0;
  let fpsStamp = performance.now();
  let uiTick = 0;

  function animate(now) {
    requestAnimationFrame(animate);
    const dt = Math.min((now - lastT) / 1000, 0.05);
    lastT = now;

    frames++;
    if (now - fpsStamp >= 1000) {
      document.getElementById('fpsCounter').textContent = `${frames} FPS`;
      frames = 0;
      fpsStamp = now;
    }

    stepPhysics(dt);
    updateCameraAndLabels();
    renderer.render(scene, camera);

    uiTick += dt;
    if (uiTick >= 0.25) {
      uiTick = 0;
      renderRosterUI();
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    if (typeof THREE === 'undefined') {
      document.getElementById('gazeboViewport').innerHTML =
        '<div style="padding:2rem;color:#f87171;font-family:monospace;">Three.js yüklenemedi. İnternet bağlantınızı kontrol edin.</div>';
      return;
    }
    initScene();
    requestAnimationFrame(animate);
  });
})();
