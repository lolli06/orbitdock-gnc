import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import {
  APPROACH_CONE_TAN,
  DOCKING_PORT_Y_M,
  KEEP_OUT_SPHERE_RADIUS_M,
  Vec3
} from '../gnc/cwDynamics';
import { RpodSimulation } from '../gnc/scenarios';

/** Scale: 1 meter in LVLH = 0.12 Three.js scene units */
const M_TO_SCENE = 0.12;

/**
 * Aerospace standard LVLH -> Three.js mapping:
 *  - LVLH y (V-bar, along-track) -> Three +X (horizontal)
 *  - LVLH x (R-bar, radial)      -> Three +Y (vertical)
 *  - LVLH z (H-bar, cross-track) -> Three -Z (depth)
 */
export function lvlhToThree(x: number, y: number, z: number): THREE.Vector3 {
  return new THREE.Vector3(y * M_TO_SCENE, x * M_TO_SCENE, -z * M_TO_SCENE);
}

export interface RpodLabelProjection {
  id: string;
  text: string;
  subtext?: string;
  x: number;
  y: number;
  visible: boolean;
  color: string;
}

export type CameraMode = 'overview' | 'corridor' | 'chaser';

/**
 * Builds the Target Satellite (with gold MLI bus, solar arrays, and -V-bar docking collar).
 */
function createTargetSatellite(): THREE.Group {
  const group = new THREE.Group();

  // Main bus (gold thermal MLI)
  const bus = new THREE.Mesh(
    new THREE.BoxGeometry(0.46, 0.36, 0.36),
    new THREE.MeshStandardMaterial({
      color: 0xd97706,
      metalness: 0.82,
      roughness: 0.28
    })
  );
  group.add(bus);

  // Solar arrays along H-bar (Three Z axis)
  const panelMat = new THREE.MeshStandardMaterial({
    color: 0x1d4ed8,
    emissive: 0x0f172a,
    metalness: 0.5,
    roughness: 0.25
  });
  const panelL = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.02, 1.35), panelMat);
  panelL.position.set(0, 0, -0.9);
  const panelR = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.02, 1.35), panelMat);
  panelR.position.set(0, 0, 0.9);
  group.add(panelL, panelR);

  // Docking collar at -V-bar (-X in Three.js)
  const collar = new THREE.Mesh(
    new THREE.CylinderGeometry(0.14, 0.16, 0.16, 20),
    new THREE.MeshStandardMaterial({
      color: 0xe2e8f0,
      metalness: 0.85,
      roughness: 0.2
    })
  );
  collar.rotation.z = Math.PI / 2;
  collar.position.set(DOCKING_PORT_Y_M * M_TO_SCENE + 0.06, 0, 0);
  group.add(collar);

  // Docking port beacon ring
  const ring = new THREE.Mesh(
    new THREE.TorusGeometry(0.15, 0.018, 12, 24),
    new THREE.MeshBasicMaterial({ color: 0x34d399 })
  );
  ring.rotation.y = Math.PI / 2;
  ring.position.set(DOCKING_PORT_Y_M * M_TO_SCENE, 0, 0);
  group.add(ring);

  return group;
}

/**
 * Builds the Chaser Spacecraft with 6 directional RCS thruster plume cones.
 */
function createChaserSpacecraft(): {
  group: THREE.Group;
  plumes: Record<'px' | 'nx' | 'py' | 'ny' | 'pz' | 'nz', THREE.Mesh>;
} {
  const group = new THREE.Group();

  // Main servicing tug body
  const body = new THREE.Mesh(
    new THREE.CylinderGeometry(0.16, 0.19, 0.42, 12),
    new THREE.MeshStandardMaterial({
      color: 0xf8fafc,
      emissive: 0x0ea5e9,
      emissiveIntensity: 0.22,
      metalness: 0.72,
      roughness: 0.24
    })
  );
  body.rotation.z = Math.PI / 2;
  group.add(body);

  // Optical / LiDAR sensor nose facing +V-bar (+X in Three.js)
  const nose = new THREE.Mesh(
    new THREE.CylinderGeometry(0.08, 0.14, 0.14, 12),
    new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      emissive: 0x22d3ee,
      emissiveIntensity: 0.75,
      metalness: 0.6,
      roughness: 0.2
    })
  );
  nose.rotation.z = -Math.PI / 2;
  nose.position.set(0.26, 0, 0);
  group.add(nose);

  // Small chaser solar wings
  const wingMat = new THREE.MeshStandardMaterial({
    color: 0x0284c7,
    metalness: 0.6,
    roughness: 0.3
  });
  const wing1 = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.015, 0.65), wingMat);
  wing1.position.set(-0.05, 0, 0.5);
  const wing2 = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.015, 0.65), wingMat);
  wing2.position.set(-0.05, 0, -0.5);
  group.add(wing1, wing2);

  // Create 6 RCS plume cones (oriented outward along thruster exhaust direction)
  const makePlume = (dir: THREE.Vector3, offset: THREE.Vector3) => {
    const geom = new THREE.ConeGeometry(0.065, 0.55, 10);
    geom.translate(0, 0.275, 0); // base at origin, tip along +Y
    const mat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.85
    });
    const mesh = new THREE.Mesh(geom, mat);
    mesh.position.copy(offset);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
    mesh.visible = false;
    group.add(mesh);
    return mesh;
  };

  // Exhaust direction is OPPOSITE to commanded thrust acceleration in LVLH:
  // LVLH +x (R-bar) -> Three +Y, so +x thrust fires plume along -Y
  // LVLH +y (V-bar) -> Three +X, so +y thrust fires plume along -X
  // LVLH +z (H-bar) -> Three -Z, so +z thrust fires plume along +Z
  const plumes = {
    px: makePlume(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, -0.18, 0)),
    nx: makePlume(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0.18, 0)),
    py: makePlume(new THREE.Vector3(-1, 0, 0), new THREE.Vector3(-0.22, 0, 0)),
    ny: makePlume(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0.24, 0, 0)),
    pz: makePlume(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0.18)),
    nz: makePlume(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, -0.18))
  };

  return { group, plumes };
}

export class RpodScene {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls;

  private targetMesh: THREE.Group;
  private chaserGroup: THREE.Group;
  private plumes: Record<'px' | 'nx' | 'py' | 'ny' | 'pz' | 'nz', THREE.Mesh>;
  private kosSphereMat: THREE.MeshBasicMaterial;
  private kosWireMat: THREE.MeshBasicMaterial;
  private waypointMesh: THREE.Mesh;

  private trueTrailLine: THREE.Line;
  private estTrailLine: THREE.Line;
  private mpcHorizonLine: THREE.Line;
  private measPoints: THREE.Points;
  private lidarRay: THREE.Line;

  private cameraMode: CameraMode = 'overview';
  private resizeObserver: ResizeObserver;

  constructor(container: HTMLElement) {
    this.container = container;

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: 'high-performance'
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x050914);
    this.scene.fog = new THREE.FogExp2(0x050914, 0.008);

    this.camera = new THREE.PerspectiveCamera(
      46,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.05,
      200
    );
    this.camera.position.set(-10.5, 9.0, 16.5);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.minDistance = 1.5;
    this.controls.maxDistance = 60;
    this.controls.target.set(-5.0, 0, 0);
    this.controls.update();

    // Lighting
    this.scene.add(new THREE.AmbientLight(0x475569, 1.5));
    const sun = new THREE.DirectionalLight(0xfffbeb, 2.6);
    sun.position.set(16, 18, 12);
    this.scene.add(sun);
    const fill = new THREE.PointLight(0x38bdf8, 1.2, 40);
    fill.position.set(-12, 4, -8);
    this.scene.add(fill);

    // Subtle starfield + LVLH orbital plane grid (V-bar / H-bar plane)
    this.scene.add(this.createStarfield());
    const grid = new THREE.GridHelper(36, 36, 0x1e3a5f, 0x0d1b33);
    grid.position.set(-4, -3.6, 0);
    this.scene.add(grid);

    // LVLH principal axis lines
    this.addAxisLine(lvlhToThree(0, -155, 0), lvlhToThree(0, 95, 0), 0x22d3ee, 0.35); // V-bar
    this.addAxisLine(lvlhToThree(-45, 0, 0), lvlhToThree(45, 0, 0), 0x38bdf8, 0.25);  // R-bar
    this.addAxisLine(lvlhToThree(0, 0, -55), lvlhToThree(0, 0, 55), 0x818cf8, 0.25);  // H-bar

    // Target Satellite
    this.targetMesh = createTargetSatellite();
    this.scene.add(this.targetMesh);

    // Keep-Out Sphere (25 m radius)
    const kosR = KEEP_OUT_SPHERE_RADIUS_M * M_TO_SCENE;
    this.kosSphereMat = new THREE.MeshBasicMaterial({
      color: 0x0ea5e9,
      transparent: true,
      opacity: 0.08,
      depthWrite: false
    });
    const kosMesh = new THREE.Mesh(new THREE.SphereGeometry(kosR, 28, 20), this.kosSphereMat);
    this.scene.add(kosMesh);

    this.kosWireMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      wireframe: true,
      transparent: true,
      opacity: 0.16
    });
    const kosWire = new THREE.Mesh(new THREE.SphereGeometry(kosR, 16, 12), this.kosWireMat);
    this.scene.add(kosWire);

    // Docking Approach Cone (+-15 deg along -V-bar from docking port)
    this.addApproachCone();

    // Chaser Spacecraft + RCS Plumes
    const chaser = createChaserSpacecraft();
    this.chaserGroup = chaser.group;
    this.plumes = chaser.plumes;
    this.scene.add(this.chaserGroup);

    // Active Guidance Waypoint marker
    this.waypointMesh = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.14, 0),
      new THREE.MeshBasicMaterial({ color: 0xc084fc, wireframe: true })
    );
    this.scene.add(this.waypointMesh);

    // True Trajectory Line (emerald)
    this.trueTrailLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.95 })
    );
    this.scene.add(this.trueTrailLine);

    // Kalman Estimated Trajectory Line (cyan)
    this.estTrailLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.6 })
    );
    this.scene.add(this.estTrailLine);

    // Receding-Horizon MPC 18s Predicted Trajectory Line (bright magenta)
    this.mpcHorizonLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0xe879f9, transparent: true, opacity: 0.95 })
    );
    this.scene.add(this.mpcHorizonLine);

    // Raw LiDAR noisy measurement points (amber)
    this.measPoints = new THREE.Points(
      new THREE.BufferGeometry(),
      new THREE.PointsMaterial({
        color: 0xfbbf24,
        size: 0.12,
        transparent: true,
        opacity: 0.55
      })
    );
    this.scene.add(this.measPoints);

    // Active LiDAR laser beam from Chaser to Target docking port
    this.lidarRay = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.4 })
    );
    this.scene.add(this.lidarRay);

    this.resizeObserver = new ResizeObserver(() => this.handleResize());
    this.resizeObserver.observe(container);
  }

  private createStarfield(): THREE.Points {
    const count = 900;
    const pos = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      const r = 45 + Math.random() * 50;
      const theta = Math.random() * Math.PI * 2;
      const phi = Math.acos(2 * Math.random() - 1);
      pos[i * 3] = r * Math.sin(phi) * Math.cos(theta);
      pos[i * 3 + 1] = r * Math.cos(phi);
      pos[i * 3 + 2] = r * Math.sin(phi) * Math.sin(theta);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    return new THREE.Points(
      g,
      new THREE.PointsMaterial({ color: 0xcbd5e1, size: 0.12, transparent: true, opacity: 0.6 })
    );
  }

  private addAxisLine(a: THREE.Vector3, b: THREE.Vector3, color: number, opacity: number): void {
    const geom = new THREE.BufferGeometry().setFromPoints([a, b]);
    const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
    this.scene.add(new THREE.Line(geom, mat));
  }

  private addApproachCone(): void {
    const coneLenM = 120;
    const coneLenScene = coneLenM * M_TO_SCENE;
    const baseRadiusScene = coneLenM * APPROACH_CONE_TAN * M_TO_SCENE;

    const coneGeom = new THREE.ConeGeometry(baseRadiusScene, coneLenScene, 32, 1, true);
    // Default cone has apex at +Y/2, base at -Y/2; rotate so apex is at docking port (+X) and opens toward -X (-V-bar)
    coneGeom.rotateZ(-Math.PI / 2);
    const coneMat = new THREE.MeshBasicMaterial({
      color: 0x10b981,
      transparent: true,
      opacity: 0.08,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const coneMesh = new THREE.Mesh(coneGeom, coneMat);
    coneMesh.position.set(DOCKING_PORT_Y_M * M_TO_SCENE - coneLenScene / 2, 0, 0);
    this.scene.add(coneMesh);

    // Range rings at 25m, 50m, 100m along -V-bar
    for (const distM of [25, 50, 100]) {
      const r = distM * APPROACH_CONE_TAN * M_TO_SCENE;
      const ringGeom = new THREE.RingGeometry(r - 0.03, r, 40);
      const ringMat = new THREE.MeshBasicMaterial({
        color: 0x34d399,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.35
      });
      const ring = new THREE.Mesh(ringGeom, ringMat);
      ring.rotation.y = Math.PI / 2;
      ring.position.set((DOCKING_PORT_Y_M - distM) * M_TO_SCENE, 0, 0);
      this.scene.add(ring);
    }
  }

  public setCameraMode(mode: CameraMode): void {
    this.cameraMode = mode;
    if (mode === 'overview') {
      this.camera.position.set(-10.5, 9.0, 16.5);
      this.controls.target.set(-5.0, 0, 0);
      this.controls.update();
    } else if (mode === 'corridor') {
      this.camera.position.set(-19.0, 2.2, 4.5);
      this.controls.target.set(-2.5, 0, 0);
      this.controls.update();
    }
  }

  private updateTrailGeometry(line: THREE.Line, trail: Vec3[]): void {
    if (trail.length < 2) return;
    const pts = trail.map((p) => lvlhToThree(p[0], p[1], p[2]));
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry().setFromPoints(pts);
  }

  public updateFrame(sim: RpodSimulation): void {
    const [tx, ty, tz] = sim.trueState;
    const chaserPos = lvlhToThree(tx, ty, tz);
    this.chaserGroup.position.copy(chaserPos);

    // Apply real integrated 6-DOF quaternions [w, x, y, z] -> Three.js (x, y, z, w)
    const tq = sim.targetAttitude.q;
    this.targetMesh.quaternion.set(tq[1], tq[2], tq[3], tq[0]);
    const cq = sim.chaserAttitude.q;
    this.chaserGroup.quaternion.set(cq[1], cq[2], cq[3], cq[0]);

    // Update RCS thruster plumes proportional to LQR control vector u = [ux, uy, uz]
    const [ux, uy, uz] = sim.lastControl;
    const thresh = 0.008;
    const setPlume = (mesh: THREE.Mesh, mag: number) => {
      if (mag > thresh && sim.phase !== 'DOCKED') {
        mesh.visible = true;
        const s = Math.min(1.6, 0.35 + mag * 7.5);
        mesh.scale.set(0.8 + mag * 2, s, 0.8 + mag * 2);
      } else {
        mesh.visible = false;
      }
    };
    setPlume(this.plumes.px, ux);
    setPlume(this.plumes.nx, -ux);
    setPlume(this.plumes.py, uy);
    setPlume(this.plumes.ny, -uy);
    setPlume(this.plumes.pz, uz);
    setPlume(this.plumes.nz, -uz);

    // Update KOS sphere color based on safety status
    if (sim.kosViolationsCount > 0) {
      this.kosSphereMat.color.setHex(0xef4444);
      this.kosWireMat.color.setHex(0xf87171);
      this.kosSphereMat.opacity = 0.16;
    } else if (sim.kosAvoidanceActive) {
      this.kosSphereMat.color.setHex(0xf59e0b);
      this.kosWireMat.color.setHex(0xfbbf24);
      this.kosSphereMat.opacity = 0.13;
    } else {
      this.kosSphereMat.color.setHex(0x0ea5e9);
      this.kosWireMat.color.setHex(0x38bdf8);
      this.kosSphereMat.opacity = 0.07;
    }

    // Update active waypoint marker
    const wpPos = lvlhToThree(
      sim.activeWaypoint[0],
      sim.activeWaypoint[1],
      sim.activeWaypoint[2]
    );
    this.waypointMesh.position.copy(wpPos);
    this.waypointMesh.rotation.y += 0.03;
    this.waypointMesh.visible = sim.phase !== 'DOCKED';

    // Update LiDAR laser beam (switches to dim red during LiDAR blackout)
    const portPos = lvlhToThree(0, DOCKING_PORT_Y_M, 0);
    const rayAttr = this.lidarRay.geometry.getAttribute('position') as THREE.BufferAttribute;
    rayAttr.setXYZ(0, chaserPos.x, chaserPos.y, chaserPos.z);
    rayAttr.setXYZ(1, portPos.x, portPos.y, portPos.z);
    rayAttr.needsUpdate = true;
    const lidarMat = this.lidarRay.material as THREE.LineBasicMaterial;
    if (sim.isLidarBlackout()) {
      lidarMat.color.setHex(0xef4444);
      lidarMat.opacity = 0.22;
    } else {
      lidarMat.color.setHex(0x38bdf8);
      lidarMat.opacity = 0.42;
    }

    // Update trajectories
    this.updateTrailGeometry(this.trueTrailLine, sim.trueTrail);
    this.updateTrailGeometry(this.estTrailLine, sim.estTrail);

    // Update live 18s MPC predicted horizon ribbon
    if (sim.predictedHorizon.length >= 2) {
      this.updateTrailGeometry(this.mpcHorizonLine, sim.predictedHorizon);
      this.mpcHorizonLine.visible = true;
    } else {
      this.mpcHorizonLine.visible = false;
    }

    if (sim.measTrail.length > 0 && sim.noiseConfig.enabled) {
      const mPts = sim.measTrail.map((p) => lvlhToThree(p[0], p[1], p[2]));
      this.measPoints.geometry.dispose();
      this.measPoints.geometry = new THREE.BufferGeometry().setFromPoints(mPts);
      this.measPoints.visible = true;
    } else {
      this.measPoints.visible = false;
    }

    // Chase-cam mode smoothly tracks Chaser
    if (this.cameraMode === 'chaser') {
      const desiredTarget = chaserPos.clone().lerp(portPos, 0.35);
      this.controls.target.lerp(desiredTarget, 0.08);
    }

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  public getProjectedLabels(sim: RpodSimulation): RpodLabelProjection[] {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    const [tx, ty, tz] = sim.trueState;

    const anchors = [
      {
        id: 'target',
        text: 'TARGET',
        subtext: 'LVLH Origin',
        pos: new THREE.Vector3(0, 0.7, 0),
        color: '#fbbf24'
      },
      {
        id: 'chaser',
        text: 'CHASER',
        subtext: sim.phase === 'DOCKED' ? 'DOCKED ✓' : `${Math.hypot(tx, ty - DOCKING_PORT_Y_M, tz).toFixed(1)} m`,
        pos: lvlhToThree(tx, ty, tz).add(new THREE.Vector3(0, 0.55, 0)),
        color: '#34d399'
      },
      {
        id: 'cone',
        text: '-V-BAR CORRIDOR',
        subtext: '±15° Approach Cone',
        pos: lvlhToThree(0, -70, 0).add(new THREE.Vector3(0, 2.4, 0)),
        color: '#10b981'
      },
      {
        id: 'kos',
        text: 'KOS 25m',
        subtext: 'Keep-Out Sphere',
        pos: lvlhToThree(26, 8, 0),
        color: '#38bdf8'
      }
    ];

    return anchors.map((a) => {
      const v = a.pos.clone().project(this.camera);
      const visible = v.z < 1 && v.x >= -1.05 && v.x <= 1.05 && v.y >= -1.05 && v.y <= 1.05;
      return {
        id: a.id,
        text: a.text,
        subtext: a.subtext,
        x: (v.x * 0.5 + 0.5) * w,
        y: (-v.y * 0.5 + 0.5) * h,
        visible,
        color: a.color
      };
    });
  }

  private handleResize(): void {
    const w = this.container.clientWidth;
    const h = Math.max(this.container.clientHeight, 1);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  public dispose(): void {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.renderer.dispose();
  }
}
