import {
  ACESFilmicToneMapping, AmbientLight, ArrowHelper, AxesHelper, Box3, BoxGeometry, BufferAttribute, BufferGeometry, Color, CylinderGeometry,
  DirectionalLight, DoubleSide, EdgesGeometry, GridHelper, Group, HemisphereLight, LineBasicMaterial, LineSegments, Matrix4, Mesh,
  MeshBasicMaterial, MeshStandardMaterial, Object3D, PerspectiveCamera, Quaternion, Raycaster, Scene, SphereGeometry, Vector2, Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import type { Cad, Component, State, Vec3 } from "./types";
import type { Shape, Urdf } from "./urdf";

export const JOINT_COLORS: Record<string, string> = {
  fixed: "#b4cbe6", revolute: "#7fe3ff", continuous: "#9df5bf", prismatic: "#ffb9f0",
};
const SELECTED = new Color(0x6cc8ff);
const PAPER_BLUE = new Color(0x2a66a8);
const EDGE_DRAWN = new LineBasicMaterial({ color: 0xeaf4ff, transparent: true, opacity: 0.92, toneMapped: false });
const SHARED = new Set<unknown>();
const EDGE_LIGHT = new LineBasicMaterial({ color: 0x7d8995, transparent: true, opacity: 0.55 });
const EDGE_DARK = new LineBasicMaterial({ color: 0x10151a, transparent: true, opacity: 0.5 });
for (const m of [EDGE_DRAWN, EDGE_LIGHT, EDGE_DARK]) SHARED.add(m);
const DEFAULT_COLOR = [0.75, 0.77, 0.8];
const MAX_EDGE_TRIANGLES = 20000;

export interface Picked { origin: Vec3; axis: Vec3; radius: number | null }
export interface ViewerEvents {
  onSelect(component: string | null, add: boolean): void;
  onHover(component: string | null, x: number, y: number): void;
  onPick(picked: Picked): void;
}
export interface ViewOptions { drawing: boolean; edges: boolean; frames: boolean; collisions: boolean; ghost: boolean }

interface Solid { mesh: Mesh<BufferGeometry, MeshStandardMaterial>; component: Component; link: string }

const toMatrix = (m: number[][]) => new Matrix4().set(
  m[0][0], m[0][1], m[0][2], m[0][3], m[1][0], m[1][1], m[1][2], m[1][3],
  m[2][0], m[2][1], m[2][2], m[2][3], 0, 0, 0, 1);

export class Viewer {
  private renderer = new WebGLRenderer({ antialias: true, alpha: true });
  private scene = new Scene();
  private camera = new PerspectiveCamera(38, 1, 0.001, 100);
  private controls: OrbitControls;
  private robot = new Group();
  private overlay = new Group();
  private grid: GridHelper | null = null;
  private geometries = new Map<string, BufferGeometry>();
  private edges = new Map<string, EdgesGeometry>();
  private solids: Solid[] = [];
  private joints = new Map<string, { node: Object3D; joint: Urdf["joints"][number] }>();
  private linkNodes = new Map<string, Object3D>();
  private collisionGroup: Object3D[] = [];
  private collisionCache = new Map<string, Promise<BufferGeometry>>();
  private values: Record<string, number> = {};
  private hidden = new Set<string>();
  private selected = new Set<string>();
  private active: string | null = null;
  private options: ViewOptions = { drawing: true, edges: true, frames: false, collisions: false, ghost: false };
  private picking = false;
  private queued = 0;
  private size = 1;
  private cad: Cad | null = null;
  private urdf: Urdf | null = null;
  private loadMesh: (file: string) => Promise<ArrayBuffer> = () => Promise.reject(new Error("not ready"));
  private observer: ResizeObserver;
  private generation = 0;

  constructor(private host: HTMLElement, private events: ViewerEvents) {
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.toneMapping = ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.15;
    host.appendChild(this.renderer.domElement);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(1, -1, 0.8);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.zoomToCursor = true;
    this.controls.addEventListener("change", () => this.draw());
    const key = new DirectionalLight(0xffffff, 2.4);
    key.position.set(2, -3, 5);
    const fill = new DirectionalLight(0xbcd4ff, 0.9);
    fill.position.set(-4, 2, 1);
    this.scene.add(new HemisphereLight(0xdfeaf5, 0x39424c, 1.5), new AmbientLight(0xffffff, 0.25), key, fill, this.robot, this.overlay);
    this.observer = new ResizeObserver(() => this.resize());
    this.observer.observe(host);
    this.listen();
    this.resize();
  }

  dispose() {
    this.observer.disconnect();
    this.controls.dispose();
    this.release();
    for (const geometry of [...this.geometries.values(), ...this.edges.values()]) geometry.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
    cancelAnimationFrame(this.queued);
  }

  private resize() {
    const { clientWidth: w, clientHeight: h } = this.host;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.draw();
  }

  /** Render on demand: a still robot costs nothing. */
  draw() {
    if (this.queued) return;
    this.queued = requestAnimationFrame(() => {
      this.queued = 0;
      this.renderer.render(this.scene, this.camera);
    });
  }

  // ------------------------------------------------------------ content

  setCad(cad: Cad, buffer: ArrayBuffer, loadMesh: (file: string) => Promise<ArrayBuffer>) {
    this.cad = cad;
    this.loadMesh = loadMesh;
    for (const [key, part] of Object.entries(cad.parts)) {
      const geometry = new BufferGeometry();
      geometry.setAttribute("position", new BufferAttribute(new Float32Array(buffer, part.vertexOffset, part.vertexCount * 3), 3));
      geometry.setIndex(new BufferAttribute(new Uint32Array(buffer, part.indexOffset, part.triangleCount * 3), 1));
      geometry.computeVertexNormals();
      geometry.computeBoundingSphere();
      this.geometries.set(key, geometry);
    }
  }

  /** Free the graphics memory of everything that is rebuilt with the robot. Part shapes are kept. */
  private release() {
    const kept = new Set<BufferGeometry>([...this.geometries.values(), ...this.edges.values()]);
    this.robot.traverse((o) => {
      const mesh = o as Mesh;
      if (mesh.geometry && !kept.has(mesh.geometry)) mesh.geometry.dispose();
      const material = mesh.material as MeshBasicMaterial | undefined;
      if (material && !SHARED.has(material)) material.dispose();
    });
  }

  private edgesOf(part: string) {
    if (this.cad!.parts[part].triangleCount > MAX_EDGE_TRIANGLES) return null;
    if (!this.edges.has(part)) this.edges.set(part, new EdgesGeometry(this.geometries.get(part)!, 28));
    return this.edges.get(part)!;
  }

  setRobot(state: State, urdf: Urdf) {
    this.generation++;
    this.urdf = urdf;
    this.release();
    this.robot.clear();
    this.solids = [];
    this.joints.clear();
    this.linkNodes.clear();
    this.collisionGroup = [];
    this.collisionCache.clear();

    const components = new Map(state.components.map((c) => [c.id, c]));
    const members = new Map(state.model.links.map((l) => [l.id, l.components]));
    const childJoints = new Map<string, Urdf["joints"]>();
    const hasParent = new Set<string>();
    for (const joint of urdf.joints) {
      if (!childJoints.has(joint.parent)) childJoints.set(joint.parent, []);
      childJoints.get(joint.parent)!.push(joint);
      hasParent.add(joint.child);
    }
    const build = (name: string, parent: Object3D) => {
      const link = urdf.links.get(name);
      if (!link || this.linkNodes.has(name)) return; // loops and duplicates are reported by the validator
      this.linkNodes.set(name, parent);
      for (const visual of link.visuals) {
        const holder = new Group();
        visual.origin.decompose(holder.position, holder.quaternion, holder.scale);
        parent.add(holder);
        if (visual.geometry.kind === "mesh") {
          holder.scale.copy(visual.geometry.scale);
          const owner = state.meshes[visual.geometry.file]?.[0];
          for (const id of (owner && members.get(owner)) || []) this.addSolid(holder, components.get(id)!, name);
        } else {
          const geometry = primitive(visual);
          if (geometry) holder.add(new Mesh(geometry, new MeshStandardMaterial({ color: 0xb9c2cb, roughness: 0.6 })));
        }
      }
      for (const joint of childJoints.get(name) ?? []) {
        const node = new Group();
        joint.origin.decompose(node.position, node.quaternion, node.scale);
        const moving = new Group();
        node.add(moving);
        parent.add(node);
        this.joints.set(joint.name, { node: moving, joint });
        build(joint.child, moving);
      }
    };
    for (const name of urdf.links.keys()) if (!hasParent.has(name)) build(name, this.robot);
    for (const name of urdf.links.keys()) if (!this.linkNodes.has(name)) build(name, this.robot);
    this.applyValues();
    this.refresh();
    if (this.options.collisions) this.addCollisions();
  }

  private addSolid(holder: Object3D, component: Component, link: string) {
    const material = new MeshStandardMaterial({ roughness: 0.55, metalness: 0.15, side: DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
    const mesh = new Mesh(this.geometries.get(component.part)!, material);
    toMatrix(component.matrix).decompose(mesh.position, mesh.quaternion, mesh.scale);
    const lines = this.edgesOf(component.part);
    if (lines) {
      const edge = new LineSegments(lines, EDGE_DRAWN);
      edge.name = "edges";
      mesh.add(edge);
    }
    holder.add(mesh);
    this.solids.push({ mesh, component, link });
  }

  private addCollisions() {
    const generation = this.generation;
    const material = new MeshBasicMaterial({ color: 0xffd45c, wireframe: true, transparent: true, opacity: 0.35, depthWrite: false });
    for (const [name, node] of this.linkNodes) {
      for (const shape of this.urdf!.links.get(name)!.collisions) {
        const holder = new Group();
        shape.origin.decompose(holder.position, holder.quaternion, holder.scale);
        node.add(holder);
        this.collisionGroup.push(holder);
        if (shape.geometry.kind === "mesh") {
          const { file, scale } = shape.geometry;
          holder.scale.copy(scale);
          if (!this.collisionCache.has(file)) {
            this.collisionCache.set(file, this.loadMesh(file).then((data) => new STLLoader().parse(data)));
          }
          this.collisionCache.get(file)!.then((geometry) => {
            if (generation !== this.generation) return;
            holder.add(new Mesh(geometry, material));
            this.draw();
          }).catch(() => { /* a missing mesh is listed in the checks */ });
        } else {
          const geometry = primitive(shape);
          if (geometry) holder.add(new Mesh(geometry, material));
        }
      }
    }
    this.draw();
  }

  // ------------------------------------------------------------ appearance

  setJointValues(values: Record<string, number>) {
    this.values = values;
    this.applyValues();
    this.refreshOverlay();
  }

  private applyValues() {
    for (const { node, joint } of this.joints.values()) {
      const mimic = joint.mimic;
      const value = mimic ? (this.values[mimic.joint] ?? 0) * mimic.multiplier + mimic.offset : this.values[joint.name] ?? 0;
      node.position.set(0, 0, 0);
      node.quaternion.identity();
      if (!joint.axis) continue;
      if (joint.type === "revolute" || joint.type === "continuous") node.quaternion.setFromAxisAngle(joint.axis, value);
      if (joint.type === "prismatic") node.position.copy(joint.axis).multiplyScalar(value);
    }
  }

  setAppearance(selected: Set<string>, active: string | null, hidden: Set<string>, options: ViewOptions) {
    const collisions = options.collisions !== this.options.collisions;
    this.selected = selected;
    this.active = active;
    this.hidden = hidden;
    this.options = options;
    this.refresh();
    if (collisions && this.urdf) {
      for (const node of this.collisionGroup) node.removeFromParent();
      this.collisionGroup = [];
      if (options.collisions) this.addCollisions();
    }
  }

  setPicking(on: boolean) {
    this.picking = on;
    this.renderer.domElement.style.cursor = on ? "crosshair" : "";
    this.refreshOverlay();
  }

  private refresh() {
    const ghost = this.options.ghost || this.options.collisions;
    for (const { mesh, component } of this.solids) {
      const chosen = this.selected.has(component.id);
      mesh.visible = !this.hidden.has(component.id);
      const [r, g, b] = component.color ?? DEFAULT_COLOR;
      if (this.options.drawing) mesh.material.color.copy(PAPER_BLUE);
      else mesh.material.color.setRGB(r, g, b, "srgb");
      if (chosen) mesh.material.color.lerp(SELECTED, 0.85);
      mesh.material.emissive.copy(chosen ? SELECTED : PAPER_BLUE);
      mesh.material.emissiveIntensity = chosen ? 0.12 : this.options.drawing ? 0.22 : 0;
      const faint = ghost && !chosen;
      if (mesh.material.transparent !== faint) mesh.material.needsUpdate = true;
      mesh.material.transparent = faint;
      mesh.material.opacity = faint ? 0.28 : 1;
      mesh.material.depthWrite = !faint;
      const edges = mesh.children[0] as LineSegments | undefined;
      if (edges) {
        edges.visible = this.options.edges;
        const dark = r * 0.3 + g * 0.59 + b * 0.11 < 0.35;
        edges.material = this.options.drawing ? (chosen ? EDGE_DARK : EDGE_DRAWN) : dark ? EDGE_LIGHT : EDGE_DARK;
      }
    }
    this.refreshOverlay();
  }

  /** Link frames and joint axes, drawn on top of the robot. */
  private refreshOverlay(preview?: Picked) {
    for (const old of this.overlay.children) (old as AxesHelper | ArrowHelper).dispose();
    this.overlay.clear();
    this.robot.updateMatrixWorld(true);
    const place = (object: Object3D, node: Object3D) => {
      node.matrixWorld.decompose(object.position, object.quaternion, object.scale);
      onTop(object);
      this.overlay.add(object);
    };
    for (const [name, node] of this.linkNodes) {
      if (this.options.frames || name === this.active) place(new AxesHelper(this.size * (name === this.active ? 0.13 : 0.08)), node);
    }
    for (const { node, joint } of this.joints.values()) {
      if (!joint.axis || joint.type === "fixed" || (!this.options.frames && joint.child !== this.active)) continue;
      this.overlay.add(this.axisArrow(
        new Vector3().setFromMatrixPosition(node.parent!.matrixWorld),
        joint.axis.clone().transformDirection(node.parent!.matrixWorld), JOINT_COLORS[joint.type] ?? "#fff"));
    }
    if (preview) this.overlay.add(this.axisArrow(new Vector3(...preview.origin), new Vector3(...preview.axis), "#ffd45c"));
    this.draw();
  }

  private axisArrow(origin: Vector3, direction: Vector3, color: string) {
    const length = this.size * 0.42;
    const arrow = new ArrowHelper(direction, origin.clone().addScaledVector(direction, -length / 2), length, color, length * 0.13, length * 0.05);
    onTop(arrow);
    return arrow;
  }

  // ------------------------------------------------------------ camera

  fit(direction?: Vec3, ids?: Set<string>) {
    const box = new Box3();
    this.robot.updateMatrixWorld(true);
    for (const { mesh, component } of this.solids) {
      if (!ids || ids.has(component.id)) box.union(new Box3().setFromBufferAttribute(mesh.geometry.getAttribute("position") as BufferAttribute).applyMatrix4(mesh.matrixWorld));
    }
    if (box.isEmpty()) return;
    const centre = box.getCenter(new Vector3());
    const radius = box.getSize(new Vector3()).length() / 2;
    if (!ids) {
      this.size = radius * 2;
      if (this.grid) this.scene.remove(this.grid);
      const step = 10 ** Math.floor(Math.log10(Math.max(this.size, 1e-3)) - 0.3);
      const cells = Math.min(60, Math.ceil((this.size * 2.5) / step / 2) * 2);
      this.grid = new GridHelper(cells * step, cells, 0x5b90c8, 0x2f659f);
      this.grid.rotateX(Math.PI / 2);
      this.scene.add(this.grid);
    }
    const view = direction ? new Vector3(...direction) : this.camera.position.clone().sub(this.controls.target);
    if (view.length() < 1e-9) view.set(1, -1, 0.7);
    const half = (this.camera.fov * Math.PI) / 360;
    const distance = (radius * 1.08) / Math.sin(Math.min(half, Math.atan(Math.tan(half) * this.camera.aspect)));
    this.camera.near = this.size / 500;
    this.camera.far = this.size * 60;
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(centre);
    this.camera.position.copy(centre).addScaledVector(view.normalize(), distance);
    this.controls.update();
    this.refreshOverlay();
  }

  // ------------------------------------------------------------ pointer

  private listen() {
    const canvas = this.renderer.domElement;
    let down: { x: number; y: number } | null = null;
    canvas.addEventListener("pointerdown", (e) => { down = { x: e.clientX, y: e.clientY }; });
    canvas.addEventListener("pointerup", (e) => {
      const moved = !down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 4;
      down = null;
      if (moved || e.button !== 0) return;
      const hit = this.hit(e);
      if (this.picking) {
        const picked = hit && this.feature(hit);
        if (picked) this.events.onPick(picked);
        return;
      }
      this.events.onSelect(hit?.solid.component.id ?? null, e.ctrlKey || e.metaKey || e.shiftKey);
    });
    let wait = 0;
    canvas.addEventListener("pointermove", (e) => {
      if (e.buttons || performance.now() - wait < 40) return;
      wait = performance.now();
      const hit = this.hit(e);
      const area = this.host.getBoundingClientRect();
      this.events.onHover(hit?.solid.component.id ?? null, e.clientX - area.left, e.clientY - area.top);
      if (this.picking) this.refreshOverlay((hit && this.feature(hit)) || undefined);
    });
    canvas.addEventListener("pointerleave", () => this.events.onHover(null, 0, 0));
  }

  private hit(e: PointerEvent) {
    const area = this.renderer.domElement.getBoundingClientRect();
    const ray = new Raycaster();
    ray.setFromCamera(new Vector2(((e.clientX - area.left) / area.width) * 2 - 1, -((e.clientY - area.top) / area.height) * 2 + 1), this.camera);
    const [first] = ray.intersectObjects(this.solids.filter((s) => s.mesh.visible).map((s) => s.mesh), false);
    if (!first) return null;
    const solid = this.solids.find((s) => s.mesh === first.object)!;
    return { solid, point: solid.mesh.worldToLocal(first.point.clone()), normal: first.face!.normal.clone() };
  }

  /** The exact CAD cylinder under the pointer, or the face normal. In the robot frame at zero joint angles. */
  private feature({ solid, point, normal }: { solid: Solid; point: Vector3; normal: Vector3 }): Picked {
    const matrix = toMatrix(solid.component.matrix);
    let best: { error: number; origin: Vector3; axis: Vector3; radius: number } | null = null;
    for (const c of this.cad!.parts[solid.component.part].cylinders) {
      const axis = new Vector3(...c.direction);
      const offset = point.clone().sub(new Vector3(...c.base));
      const along = offset.dot(axis);
      const error = Math.abs(offset.addScaledVector(axis, -along).length() - c.radius);
      if (error > c.radius * 0.03 + 1e-4 || along < c.start - 1e-4 || along > c.end + 1e-4 || Math.abs(normal.dot(axis)) > 0.05) continue;
      if (!best || error < best.error) {
        best = { error, axis, radius: c.radius, origin: new Vector3(...c.base).addScaledVector(axis, (c.start + c.end) / 2) };
      }
    }
    const origin = (best?.origin ?? point.clone()).applyMatrix4(matrix);
    const axis = (best?.axis.clone() ?? normal.clone()).applyQuaternion(new Quaternion().setFromRotationMatrix(matrix)).normalize();
    const tidy = (v: Vector3) => v.toArray().map((x) => (Math.abs(x) < 1e-7 ? 0 : Number(x.toFixed(9)))) as Vec3;
    return { origin: tidy(origin), axis: tidy(axis), radius: best?.radius ?? null };
  }
}

function primitive(shape: Shape): BufferGeometry | null {
  const g = shape.geometry;
  if (g.kind === "box") return new BoxGeometry(g.size.x, g.size.y, g.size.z);
  if (g.kind === "cylinder") return new CylinderGeometry(g.radius, g.radius, g.length, 40).rotateX(Math.PI / 2);
  if (g.kind === "sphere") return new SphereGeometry(g.radius, 32, 20);
  return null;
}

function onTop(object: Object3D) {
  object.traverse((o) => {
    const material = (o as Mesh).material as MeshBasicMaterial | undefined;
    if (!material) return;
    material.depthTest = false;
    material.transparent = true;
    o.renderOrder = 10;
  });
}
