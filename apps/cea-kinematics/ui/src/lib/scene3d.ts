import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { EnvironmentMesh } from './mesh';
import { colorize, type ColorMode, type PointCloud } from './pointcloud';

export interface SceneSettings {
  pointSize: number;
  colorMode: ColorMode;
  showGrid: boolean;
  showAxes: boolean;
  showTrail: boolean;
  /** Draw the imported environment geometry (absent = on). */
  showEnvironment?: boolean;
}

export const DEFAULT_SETTINGS: SceneSettings = { pointSize: 2, colorMode: 'shaded', showGrid: false, showAxes: false, showTrail: false, showEnvironment: true };

/** Meshes above this many triangles are drawn without their edge overlay (the overlay costs a pass over every triangle). */
const EDGE_OVERLAY_MAX_TRIANGLES = 20_000;

/** World z of the ground plane relative to the LiDAR (the simulated sensor is mounted 1.8 m up). */
const GROUND_Z = -1.8;
/** Orbit target: a point on the road ahead of the sensor. */
const TARGET = new THREE.Vector3(14, 0, GROUND_Z + 1);

/**
 * Owns the Three.js scene: a Z-up (x forward, y left, z up) world with an optional grid and axes, the LiDAR
 * point cloud (one preallocated, growable buffer; drawRange selects the live points), a marker for the
 * sensor platform and a drone marker + trail. Nothing is drawn that is not data or an explicit aid.
 *
 * Controls: left-drag orbit, right-drag (or shift+left-drag) pan, wheel zoom towards the cursor, double-click
 * reset. Renders on demand (data change, control change, resize), not continuously; dispose() releases every
 * GPU resource.
 */
export class SceneController {
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene = new THREE.Scene();
  private readonly camera: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly grid: THREE.GridHelper;
  private readonly axes: THREE.AxesHelper;
  private readonly points: THREE.Points;
  private readonly trail: THREE.Line;
  private readonly drone: THREE.Mesh;
  private readonly platform: THREE.Mesh;
  private readonly environment = new THREE.Group();
  private readonly environmentItems = new Map<string, THREE.Object3D[]>();
  private pointCapacity = 4096;
  private trailCapacity = 5600;
  private raf = 0;
  private disposed = false;
  private readonly ro: ResizeObserver;
  private settings: SceneSettings = { ...DEFAULT_SETTINGS };
  private cloud: PointCloud | null = null;
  pointCount = 0;

  constructor(private readonly host: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setClearColor(0x000000);
    host.appendChild(this.renderer.domElement);

    this.camera = new THREE.PerspectiveCamera(50, 1, 0.1, 600);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.rotateSpeed = 0.7;
    this.controls.zoomSpeed = 1.1;
    this.controls.panSpeed = 0.9;
    this.controls.screenSpacePanning = true;
    this.controls.zoomToCursor = true;
    this.controls.minDistance = 2;
    this.controls.maxDistance = 220;
    this.controls.maxPolarAngle = Math.PI * 0.97;
    this.controls.addEventListener('change', () => this.requestRender());
    this.renderer.domElement.addEventListener('dblclick', this.onDoubleClick);
    this.resetView();

    this.grid = new THREE.GridHelper(160, 80, 0x3a3a42, 0x1f1f25);
    this.grid.rotation.x = Math.PI / 2; // GridHelper lies in XZ; rotate into the XY ground plane
    this.grid.position.z = GROUND_Z;
    this.axes = new THREE.AxesHelper(3);
    this.scene.add(this.grid, this.axes);
    this.environment.matrixAutoUpdate = false;   // placed by setEnvironment: world (ENU) -> the sensor frame the point clouds use
    this.scene.add(this.environment);

    const pg = new THREE.BufferGeometry();
    pg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.pointCapacity * 3), 3));
    pg.setAttribute('color', new THREE.BufferAttribute(new Float32Array(this.pointCapacity * 3), 3));
    pg.setDrawRange(0, 0);
    this.points = new THREE.Points(pg, new THREE.PointsMaterial({ size: 2, sizeAttenuation: false, vertexColors: true }));
    this.points.frustumCulled = false;
    this.scene.add(this.points);

    const tg = new THREE.BufferGeometry();
    tg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.trailCapacity * 3), 3));
    tg.setDrawRange(0, 0);
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: 0x6fa8dc }));
    this.trail.frustumCulled = false;
    this.scene.add(this.trail);

    // The platform the LiDAR sits on (a car-sized box under the sensor), so the cloud has a visible origin.
    this.platform = new THREE.Mesh(new THREE.BoxGeometry(4.2, 1.8, 1.2), new THREE.MeshBasicMaterial({ color: 0x8a2d2a, wireframe: true }));
    this.platform.position.z = GROUND_Z + 0.6;
    this.drone = new THREE.Mesh(new THREE.SphereGeometry(0.6, 12, 8), new THREE.MeshBasicMaterial({ color: 0xd9736f, wireframe: true }));
    this.drone.visible = false;
    this.scene.add(this.platform, this.drone);

    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(host);
    this.resize();
  }

  private onDoubleClick = (): void => this.resetView();

  /** Behind and above the sensor, looking down the road. */
  resetView(): void {
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-13, -8, 8.5);
    this.controls.target.copy(TARGET);
    this.camera.lookAt(TARGET);
    this.controls.update();
    this.requestRender();
  }

  /** Straight-down view (the "2D" mode of the viewport strip). */
  topDownView(): void {
    this.camera.up.set(1, 0, 0); // keep "forward" pointing up the screen
    this.camera.position.set(14, 0.001, 70);
    this.controls.target.set(14, 0, GROUND_Z);
    this.camera.lookAt(14, 0, GROUND_Z);
    this.controls.update();
    this.requestRender();
  }

  /** Moves the camera towards (factor < 1) or away from (factor > 1) the orbit target. */
  zoomBy(factor: number): void {
    const offset = this.camera.position.clone().sub(this.controls.target);
    const len = Math.min(this.controls.maxDistance, Math.max(this.controls.minDistance, offset.length() * factor));
    this.camera.position.copy(this.controls.target).add(offset.setLength(len));
    this.controls.update();
    this.requestRender();
  }

  apply(settings: SceneSettings): void {
    const recolour = settings.colorMode !== this.settings.colorMode;
    this.settings = settings;
    (this.points.material as THREE.PointsMaterial).size = settings.pointSize;
    this.grid.visible = settings.showGrid;
    this.axes.visible = settings.showAxes;
    this.trail.visible = settings.showTrail;
    this.environment.visible = settings.showEnvironment !== false;
    if (recolour) this.recolor();
    this.requestRender();
  }

  /** Replaces the displayed point cloud; null clears it. */
  setPointCloud(cloud: PointCloud | null): void {
    this.cloud = cloud;
    const n = cloud ? cloud.xyz.length / 3 : 0;
    if (n > this.pointCapacity) {
      this.pointCapacity = Math.max(n, this.pointCapacity * 2);
      const g = this.points.geometry;
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(this.pointCapacity * 3), 3));
      g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(this.pointCapacity * 3), 3));
    }
    const g = this.points.geometry;
    if (cloud && n > 0) {
      const pos = g.getAttribute('position') as THREE.BufferAttribute;
      (pos.array as Float32Array).set(cloud.xyz);
      pos.needsUpdate = true;
      this.recolor();
    }
    g.setDrawRange(0, n);
    this.pointCount = n;
    this.requestRender();
  }

  /**
   * Shows imported environment geometry. `toSensor` is the column-major world -> sensor transform (see lib/mesh.ts worldToSensor); it
   * is applied to the whole group, so a moving rover costs one matrix update, never a geometry rebuild. Geometry is rebuilt only when
   * a mesh's content hash (`key`) is new; meshes no longer listed are removed and their GPU resources released.
   */
  setEnvironment(meshes: readonly EnvironmentMesh[], toSensor: readonly number[] | null): void {
    const keep = new Set(meshes.map((m) => m.key));
    for (const [key, objs] of this.environmentItems) {
      if (keep.has(key)) continue;
      for (const o of objs) {
        this.environment.remove(o);
        const mesh = o as THREE.Mesh;
        mesh.geometry?.dispose?.();
        (mesh.material as THREE.Material | undefined)?.dispose?.();
      }
      this.environmentItems.delete(key);
    }
    for (const m of meshes) {
      if (this.environmentItems.has(m.key)) continue;
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(m.positions, 3));
      g.setIndex(new THREE.BufferAttribute(m.indices, 1));
      g.computeVertexNormals();
      const face = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0x35506b, transparent: true, opacity: 0.32, side: THREE.DoubleSide, depthWrite: false }));
      const objs: THREE.Object3D[] = [face];
      if (m.triangles <= EDGE_OVERLAY_MAX_TRIANGLES) objs.push(new THREE.LineSegments(new THREE.EdgesGeometry(g, 25), new THREE.LineBasicMaterial({ color: 0x6f9cc4 })));
      for (const o of objs) {
        o.frustumCulled = false;
        this.environment.add(o);
      }
      this.environmentItems.set(m.key, objs);
    }
    if (toSensor) this.environment.matrix.fromArray(toSensor as number[]);
    else this.environment.matrix.identity();
    this.environment.matrixWorldNeedsUpdate = true;
    this.requestRender();
  }

  /** Re-colours the current points (after a colour-mode change or new data). */
  recolor(): void {
    if (!this.cloud) return;
    const col = this.points.geometry.getAttribute('color') as THREE.BufferAttribute;
    colorize(this.cloud.xyz, this.cloud.intensity, col.array as Float32Array, this.settings.colorMode);
    col.needsUpdate = true;
    this.requestRender();
  }

  /** Drone path in the same Z-up world (x east, y north, z up; metres). */
  setDrone(path: readonly { x: number; y: number; z: number }[]): void {
    const n = Math.min(path.length, this.trailCapacity);
    const pos = this.trail.geometry.getAttribute('position') as THREE.BufferAttribute;
    for (let i = 0; i < n; i++) {
      const p = path[path.length - n + i]!;
      (pos.array as Float32Array).set([p.x, p.y, p.z], i * 3);
    }
    pos.needsUpdate = true;
    this.trail.geometry.setDrawRange(0, n);
    const last = path[path.length - 1];
    this.drone.visible = !!last && this.settings.showTrail;
    if (last) this.drone.position.set(last.x, last.y, last.z);
    this.requestRender();
  }

  private resize(): void {
    if (this.disposed) return;
    const w = Math.max(this.host.clientWidth, 1);
    const h = Math.max(this.host.clientHeight, 1);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.requestRender();
  }

  requestRender(): void {
    if (this.raf || this.disposed) return;
    this.raf = requestAnimationFrame(() => {
      this.raf = 0;
      if (!this.disposed) this.renderer.render(this.scene, this.camera);
    });
  }

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.raf);
    this.ro.disconnect();
    this.renderer.domElement.removeEventListener('dblclick', this.onDoubleClick);
    this.controls.dispose();
    this.scene.traverse((o) => {
      const m = o as THREE.Mesh;
      m.geometry?.dispose?.();
      const mat = m.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose?.();
    });
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
