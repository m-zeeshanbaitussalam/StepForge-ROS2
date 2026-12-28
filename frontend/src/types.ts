export type Vec3 = [number, number, number];
export type JointType = "fixed" | "revolute" | "continuous" | "prismatic";
export type Collision = "hull" | "hulls" | "mesh" | "box" | "cylinder" | "none";
export type LimitKey = "lower" | "upper" | "effort" | "velocity";

export interface Joint {
  id: string; name: string; parent: string; child: string; type: JointType;
  origin: Vec3; rpy: Vec3; axis: Vec3 | null;
  limit: Record<LimitKey, number | null>;
  confirmed: boolean; extras: string[];
}
export interface Link {
  id: string; name: string; components: string[]; collision: Collision; mass: number | null;
  inertial: { mass: number; com: Vec3; inertia: number[] } | null;
}
export interface Model {
  package: string; robot: string; license: string; distro: "humble" | "jazzy"; ros2Control: boolean; maintainer: { name: string; email: string };
  visualFormat: "dae" | "stl"; dummyRoot: string; frame: { up: string; origin: Vec3 };
  materials: Record<string, { name: string; density: number }>;
  estimated: string[];
  grouping: "subassembly" | "part"; root: string; rootConfirmed: boolean;
  links: Link[]; joints: Joint[]; extras: string[]; override: boolean;
}
export interface Component {
  id: string; name: string; part: string; color: Vec3 | null; matrix: number[][]; bbox: [Vec3, Vec3];
  solid: boolean; volume: number | null; density: number | null; material: string | null; densityFrom: "user" | "step" | "unknown";
}
export interface Connection {
  a: string; b: string; kind: string; text: string; options: JointType[];
  axes: { origin: Vec3; axis: Vec3; radius: number; clearance: number; length: number }[];
}
export interface Issue {
  level: "error" | "warning" | "info"; code: string; message: string; line: number | null; element: string | null;
}
export interface Inertial {
  mass?: number; com?: Vec3; inertia?: number[]; source?: string; assumption?: string | null;
  missing?: "no_density" | "not_solid"; components?: string[];
}
export interface State {
  source: string; header: { schema: string | null; system: string | null };
  model: Model; components: Component[]; inertials: Record<string, Inertial>;
  connections: Connection[]; meshes: Record<string, [string, string]>; urdf: string; issues: Issue[];
  onlyInText?: string[];
}
export interface Part {
  vertexOffset: number; vertexCount: number; indexOffset: number; triangleCount: number;
  cylinders: { base: Vec3; direction: Vec3; radius: number; start: number; end: number; hole: boolean }[];
}
export interface CadNode {
  id: string; name: string; parent: string | null; kind: "assembly" | "part"; component: string | null; children: string[];
}
export interface Cad { parts: Record<string, Part>; nodes: Record<string, CadNode>; root: string }
