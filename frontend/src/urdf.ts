/** Minimal URDF reader for the live preview. The text in the editor is the single source of what is shown. */
import { Matrix4, Quaternion, Vector3 } from "three";

export interface Shape {
  origin: Matrix4;
  geometry: { kind: "mesh"; file: string; scale: Vector3 } | { kind: "box"; size: Vector3 }
    | { kind: "cylinder"; radius: number; length: number } | { kind: "sphere"; radius: number };
}
export interface UrdfLink { name: string; visuals: Shape[]; collisions: Shape[] }
export interface UrdfJoint {
  name: string; type: string; parent: string; child: string; origin: Matrix4; axis: Vector3 | null;
  lower: number | null; upper: number | null; mimic: { joint: string; multiplier: number; offset: number } | null;
}
export interface Urdf { links: Map<string, UrdfLink>; joints: UrdfJoint[] }

const numbers = (text: string | null | undefined, fallback: number[]) => {
  const out = (text ?? "").trim().split(/\s+/).map(Number);
  return out.length === fallback.length && out.every(Number.isFinite) ? out : fallback;
};
const one = (text: string | null | undefined) => {
  if (text == null || text.trim() === "") return null;
  const value = Number(text);
  return Number.isFinite(value) ? value : null;
};
const child = (node: Element, tag: string) => Array.from(node.children).find((c) => c.tagName === tag);

export function rpyMatrix(x: number, y: number, z: number, r: number, p: number, w: number): Matrix4 {
  const q = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), w)
    .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), p))
    .multiply(new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), r));
  return new Matrix4().compose(new Vector3(x, y, z), q, new Vector3(1, 1, 1));
}

function origin(node: Element): Matrix4 {
  const o = child(node, "origin");
  const [x, y, z] = numbers(o?.getAttribute("xyz"), [0, 0, 0]);
  const [r, p, w] = numbers(o?.getAttribute("rpy"), [0, 0, 0]);
  return rpyMatrix(x, y, z, r, p, w);
}

function shapes(link: Element, tag: string): Shape[] {
  const out: Shape[] = [];
  for (const node of Array.from(link.children).filter((c) => c.tagName === tag)) {
    const body = child(node, "geometry")?.firstElementChild;
    if (!body) continue;
    const base = { origin: origin(node) };
    if (body.tagName === "mesh") {
      const file = (body.getAttribute("filename") ?? "").split("/").pop() ?? "";
      out.push({ ...base, geometry: { kind: "mesh", file, scale: new Vector3(...numbers(body.getAttribute("scale"), [1, 1, 1])) } });
    } else if (body.tagName === "box") {
      out.push({ ...base, geometry: { kind: "box", size: new Vector3(...numbers(body.getAttribute("size"), [0, 0, 0])) } });
    } else if (body.tagName === "cylinder") {
      out.push({ ...base, geometry: { kind: "cylinder", radius: one(body.getAttribute("radius")) ?? 0, length: one(body.getAttribute("length")) ?? 0 } });
    } else if (body.tagName === "sphere") {
      out.push({ ...base, geometry: { kind: "sphere", radius: one(body.getAttribute("radius")) ?? 0 } });
    }
  }
  return out;
}

/** Returns null while the text is not well-formed, so the preview can keep the last good robot. */
export function parseUrdf(text: string): Urdf | null {
  const doc = new DOMParser().parseFromString(text, "application/xml");
  const robot = doc.documentElement;
  if (doc.querySelector("parsererror") || robot.tagName !== "robot") return null;
  const links = new Map<string, UrdfLink>();
  const joints: UrdfJoint[] = [];
  for (const node of Array.from(robot.children)) {
    const name = node.getAttribute("name") ?? "";
    if (node.tagName === "link" && !links.has(name)) {
      links.set(name, { name, visuals: shapes(node, "visual"), collisions: shapes(node, "collision") });
    } else if (node.tagName === "joint") {
      const axis = child(node, "axis");
      const limit = child(node, "limit");
      const mimic = child(node, "mimic");
      const type = node.getAttribute("type") ?? "fixed";
      const direction = axis ? new Vector3(...numbers(axis.getAttribute("xyz"), [0, 0, 0])) : null;
      joints.push({
        name, type, origin: origin(node),
        parent: child(node, "parent")?.getAttribute("link") ?? "", child: child(node, "child")?.getAttribute("link") ?? "",
        axis: direction && direction.length() > 1e-9 ? direction.normalize() : null,
        lower: one(limit?.getAttribute("lower")), upper: one(limit?.getAttribute("upper")),
        mimic: mimic ? {
          joint: mimic.getAttribute("joint") ?? "", multiplier: one(mimic.getAttribute("multiplier")) ?? 1,
          offset: one(mimic.getAttribute("offset")) ?? 0,
        } : null,
      });
    }
  }
  return { links, joints };
}
