import { useState } from "react";
import type { Act, Edit, Selection } from "./App";
import { fixAll, MaterialForAll, SurfaceParts } from "./Issues";
import type { Collision, Joint, JointType, LimitKey, State, Vec3 } from "./types";
import { rpyMatrix } from "./urdf";
import { Field, Icon } from "./ui";
import type { Picked } from "./viewer";
import { Euler, Matrix4, Quaternion, Vector3 } from "three";

export const MATERIALS: [string, number][] = [
  ["Aluminium 6061", 2700], ["Steel", 7850], ["Stainless steel 304", 8000], ["Titanium Ti-6Al-4V", 4430], ["Brass", 8500],
  ["ABS", 1040], ["PLA, solid", 1240], ["PETG, solid", 1270], ["Nylon PA6", 1140], ["POM (Delrin)", 1410], ["Polycarbonate", 1200],
  ["Rubber", 1200], ["Carbon fibre laminate", 1600],
];
const TYPES: [JointType, string, string][] = [
  ["fixed", "Fixed", "No motion"], ["revolute", "Revolute", "Turns between two limits"],
  ["continuous", "Continuous", "Turns without limits"], ["prismatic", "Prismatic", "Slides along an axis"],
];
const DEG = 180 / Math.PI;
const show = (value: number, digits = 4) => String(Number(value.toFixed(digits)) + 0);

interface Props {
  state: State; selection: Selection; edit: Edit; act: Act; metric: boolean; setMetric: (on: boolean) => void;
  values: Record<string, number>; setValues: (next: Record<string, number>) => void;
  picking: boolean; setPicking: (on: boolean) => void; select: (next: Selection) => void;
}

export function applyAxis(joint: Joint, picked: Pick<Picked, "origin" | "axis">): void {
  joint.origin = picked.origin;
  joint.axis = picked.axis;
}

export function Inspector(props: Props) {
  const { state, selection } = props;
  const [tab, setTab] = useState<"joint" | "link">("joint");
  const link = selection.links.length ? state.model.links.find((l) => l.id === selection.links[selection.links.length - 1]) : undefined;
  if (!link) return <Overview {...props} />;
  const joint = state.model.joints.find((j) => j.child === link.id);
  return (
    <section className="panel inspector" aria-label="Joint and link settings">
      <div className="tabs">
        <button role="tab" aria-selected={tab === "joint"} onClick={() => setTab("joint")}>Joint</button>
        <button role="tab" aria-selected={tab === "link"} onClick={() => setTab("link")}>Link and mass</button>
        <span className="tabs-title">{link.name}</span>
        <span className="seg small" role="group" aria-label="Units">
          <button aria-pressed={!props.metric} onClick={() => props.setMetric(false)}>mm, °</button>
          <button aria-pressed={props.metric} onClick={() => props.setMetric(true)}>m, rad</button>
        </span>
      </div>
      <div className="inspector-body">
        {tab === "link" ? <LinkPanel {...props} id={link.id} />
          : joint ? <JointPanel key={joint.id} {...props} joint={joint} /> : <BasePanel {...props} id={link.id} />}
      </div>
    </section>
  );
}

function Overview({ state, select, edit }: Props) {
  const unknown = state.components.filter((c) => !c.density);
  const todo = state.model.joints.filter((j) => !j.confirmed);
  const name = (id: string) => state.model.links.find((l) => l.id === id)!.name;
  return (
    <section className="panel inspector" aria-label="Joint and link settings">
      <div className="tabs"><span className="tabs-title">Joints</span></div>
      <div className="inspector-body">
        <p className="prose">
          {todo.length
            ? "A STEP file stores shapes and positions, not joints. Say how each link moves; until then it stays fixed in its CAD position."
            : "Every joint is confirmed. Select a link to change it, or drag the sliders to test the motion."}
        </p>
        {(unknown.length > 0 || todo.length > 1) && (
          <div className="bulk">
            {unknown.length > 0 && (
              <label>
                <span>{unknown.length} part{unknown.length > 1 ? "s have" : " has"} no density, so mass and inertia are missing.</span>
                <MaterialForAll state={state} edit={edit} />
              </label>
            )}
            {todo.length > 1 && <button onClick={() => fixAll(edit)}>
              Confirm the remaining {todo.length} joints as fixed</button>}
          </div>
        )}
        <div className="todo-list">
          {(todo.length ? todo : state.model.joints).map((j) => (
            <button key={j.id} onClick={() => select({ links: [j.child], components: [] })}>
              <span className={`kind ${j.type}${j.confirmed ? "" : " todo"}`}><Icon name={j.type} size={14} /></span>
              {name(j.parent)} <span className="muted">to</span> {name(j.child)}
            </button>
          ))}
        </div>
      </div>
    </section>
  );
}

function BasePanel({ state, id, edit, act }: Props & { id: string }) {
  const { model } = state;
  return (
    <div className="columns">
      <div>
        <p className="prose">This is the base link. It has no joint: every other link hangs from it.</p>
        {!model.rootConfirmed && (
          <p className="evidence">
            It was assumed from its name and position. Select another link and choose "Use as base link" if this is wrong.
            <button className="primary" onClick={() => edit((m) => { m.rootConfirmed = true; })}>Confirm as base link</button>
          </p>
        )}
        <p className="hint">The grid shows the robot origin, at height 0.</p>
        <button className="primary" onClick={() => act("set_frame", { origin: "ground" })}>Put the robot on the ground</button>
        <button onClick={() => act("set_frame", { origin: "base" })}>Origin at the bottom of this link</button>
        <button onClick={() => act("set_frame", { origin: "cad" })}>Use the CAD origin</button>
      </div>
      <Rename state={state} id={id} edit={edit} />
    </div>
  );
}

function Rename({ state, id, edit }: Pick<Props, "state" | "edit"> & { id: string }) {
  const link = state.model.links.find((l) => l.id === id)!;
  return <Field wide label="Link name" value={link.name} onCommit={(v) => v && edit((m) => {
    const target = m.links.find((l) => l.id === id)!;
    const joint = m.joints.find((j) => j.child === id);
    if (joint && joint.name === `${target.name}_joint`) joint.name = `${v}_joint`;
    target.name = v;
  })} />;
}

function JointPanel(props: Props & { joint: Joint }) {
  const { state, joint, edit, act, metric, values, setValues, picking, setPicking } = props;
  const { model } = state;
  const change = (fn: (j: Joint) => void) => edit((m) => fn(m.joints.find((j) => j.id === joint.id)!));
  const name = (id: string) => model.links.find((l) => l.id === id)!.name;
  const evidence = state.connections.find((c) => (c.a === joint.parent && c.b === joint.child) || (c.b === joint.parent && c.a === joint.child));
  const moves = joint.type !== "fixed";
  const slides = joint.type === "prismatic";
  const length = metric ? 1 : 1000;
  const angle = metric ? 1 : DEG;
  const lengthUnit = metric ? "m" : "mm";
  const angleUnit = metric ? "rad" : "°";

  const setType = (type: JointType) => change((j) => {
    if (j.type !== type) for (const k of ["lower", "upper"] as LimitKey[]) if ((j.type === "prismatic") !== (type === "prismatic")) j.limit[k] = null;
    j.type = type;
    j.confirmed = true;
    // The user has just chosen the motion. If the CAD offers exactly one line for it, start from that line.
    const axes = evidence?.axes ?? [];
    if (type !== "fixed" && !j.axis && axes.length && (axes.length === 1 || (type === "prismatic" && evidence!.kind === "parallel_axes"))) {
      j.axis = axes[0].axis;
      if (type !== "prismatic") j.origin = axes[0].origin;
    }
  });
  const vector = (key: "origin" | "rpy" | "axis", index: number, text: string, scale: number) => {
    if (text === "") return;
    change((j) => {
      const next = [...(j[key] ?? [0, 0, 0])] as Vec3;
      next[index] = Number(text) / scale;
      if (key === "axis" && next.every((v) => v === 0)) return;
      j[key] = next;
    });
  };
  const limit = (key: LimitKey, label: string, scale: number, unit: string) => (
    <Field numeric label={label} unit={unit} missing={joint.limit[key] === null && joint.type !== "continuous"} placeholder="required"
      value={joint.limit[key] === null ? "" : show(joint.limit[key]! * scale)}
      onCommit={(t) => change((j) => { j.limit[key] = t === "" ? null : Number(t) / scale; })} />
  );
  const alignZ = () => change((j) => {
    const q = new Quaternion().setFromUnitVectors(new Vector3(0, 0, 1), new Vector3(...j.axis!).normalize());
    const e = new Euler().setFromQuaternion(q, "ZYX");
    j.rpy = [e.x, e.y, e.z];
  });
  const locals = (() => {
    if (!joint.axis) return null;
    const m = rpyMatrix(0, 0, 0, ...joint.rpy);
    return new Vector3(...joint.axis).applyMatrix4(new Matrix4().copy(m).invert()).toArray();
  })();
  const range: [number, number] = joint.type === "continuous" ? [-Math.PI, Math.PI]
    : [joint.limit.lower ?? (slides ? -0.05 : -Math.PI), joint.limit.upper ?? (slides ? 0.05 : Math.PI)];
  const value = values[joint.name] ?? 0;

  return (
    <div className="columns">
      <div>
        <div className="sentence">
          <strong>{name(joint.child)}</strong> attaches to{" "}
          <select value={joint.parent} aria-label="Parent link" onChange={(e) => act("set_parent", { link: joint.child, parent: e.target.value })}>
            {model.links.filter((l) => l.id !== joint.child).map((l) => <option key={l.id} value={l.id}>{l.name}</option>)}
          </select>
        </div>
        <div className={`types${joint.confirmed ? "" : " open"}`} role="group" aria-label="Joint type">
          {TYPES.map(([type, label, hint]) => (
            <button key={type} title={hint} className={type} aria-pressed={joint.confirmed && joint.type === type} onClick={() => setType(type)}>
              <Icon name={type} />{label}
            </button>
          ))}
        </div>
        {!joint.confirmed && <p className="hint todo">Not confirmed yet. Choose how this link moves, or Fixed if it does not.</p>}
        <div className="evidence">
          <b>Found in the CAD</b>
          <span>{evidence ? evidence.text : "These two links do not touch, so the CAD gives no hint about this joint."}</span>
          {evidence && evidence.axes.length > 0 && (
            <div className="axes">{evidence.axes.slice(0, 6).map((a, i) => (
              <button key={i} onClick={() => change((j) => applyAxis(j, a))} title={`Through ${a.origin.map((v) => show(v * 1000, 2)).join(", ")} mm`}>
                Use axis Ø{show(a.radius * 2000, 2)} mm
              </button>
            ))}</div>
          )}
        </div>
        <button className="link" onClick={() => act("set_root", { link: joint.child })}>Use {name(joint.child)} as base link</button>
      </div>

      <div>
        <div className="group-head"><h3>Joint origin <span className="muted">{lengthUnit}</span></h3>
          <button className={picking ? "primary" : ""} onClick={() => setPicking(!picking)}><Icon name="target" size={14} />{picking ? "Cancel" : "Pick in 3D"}</button>
        </div>
        <div className="triple">{(["X", "Y", "Z"] as const).map((l, i) => (
          <Field key={l} numeric label={l} value={show(joint.origin[i] * length, metric ? 6 : 3)} onCommit={(t) => vector("origin", i, t, length)} />
        ))}</div>
        {moves && (
          <>
            <div className="group-head"><h3>Axis</h3>
              <span className="mini">
                {([["X", [1, 0, 0]], ["Y", [0, 1, 0]], ["Z", [0, 0, 1]]] as [string, Vec3][]).map(([l, a]) => (
                  <button key={l} onClick={() => change((j) => { j.axis = a; })}>{l}</button>
                ))}
                <button disabled={!joint.axis} onClick={() => change((j) => { j.axis = j.axis!.map((v) => 0 - v) as Vec3; })}>Reverse</button>
              </span>
            </div>
            <div className="triple">{(["X", "Y", "Z"] as const).map((l, i) => (
              <Field key={l} numeric label={l} missing={!joint.axis} placeholder="required" value={joint.axis ? show(joint.axis[i], 6) : ""}
                onCommit={(t) => vector("axis", i, t, 1)} />
            ))}</div>
          </>
        )}
        <details>
          <summary>Link frame orientation, {metric ? "rad" : "degrees"}</summary>
          <div className="triple">{(["Roll", "Pitch", "Yaw"] as const).map((l, i) => (
            <Field key={l} numeric label={l} value={show(joint.rpy[i] * angle, metric ? 6 : 3)} onCommit={(t) => vector("rpy", i, t, angle)} />
          ))}</div>
          <span className="mini">
            <button onClick={() => change((j) => { j.rpy = [0, 0, 0]; })}>Parallel to the robot</button>
            <button disabled={!joint.axis} onClick={alignZ}>Z along the axis</button>
          </span>
          {moves && locals && <p className="hint">Axis written in the URDF: {locals.map((v) => show(v, 4)).join("  ")}</p>}
        </details>
        <p className="hint">Origin and axis are in the robot frame, at the CAD pose.</p>
      </div>

      <div>
        {moves ? (
          <>
            <div className="group-head"><h3>Limits</h3></div>
            <div className="pair">
              {joint.type !== "continuous" && limit("lower", "Lower", slides ? length : angle, slides ? lengthUnit : angleUnit)}
              {joint.type !== "continuous" && limit("upper", "Upper", slides ? length : angle, slides ? lengthUnit : angleUnit)}
              {limit("effort", slides ? "Max force" : "Max torque", 1, slides ? "N" : "N·m")}
              {limit("velocity", "Max speed", slides ? length : angle, `${slides ? lengthUnit : angleUnit}/s`)}
            </div>
            <div className="group-head"><h3>Test the motion</h3>
              <output className="num">{show(value * (slides ? length : angle), 1)} {slides ? lengthUnit : angleUnit}</output>
            </div>
            <input type="range" min={range[0]} max={range[1]} step={(range[1] - range[0]) / 400} value={value} disabled={!joint.axis}
              aria-label="Test the motion" onChange={(e) => setValues({ ...values, [joint.name]: Number(e.target.value) })} />
            <span className="mini"><button disabled={!value} onClick={() => setValues({ ...values, [joint.name]: 0 })}>Back to CAD pose</button></span>
          </>
        ) : <p className="hint">Fixed joints need no axis or limits.</p>}
        <Field wide label="Joint name" value={joint.name} onCommit={(v) => v && change((j) => { j.name = v; })} />
      </div>
    </div>
  );
}

function LinkPanel({ state, id, edit, selection, metric }: Props & { id: string }) {
  const { model } = state;
  const link = model.links.find((l) => l.id === id)!;
  const body = state.inertials[id];
  const group = selection.links.length > 1 ? model.links.filter((l) => selection.links.includes(l.id)) : [link];
  const all = state.components.filter((c) => group.some((l) => l.components.includes(c.id)));
  const scope = all.filter((c) => selection.components.includes(c.id));
  const members = scope.length ? scope : all;
  const labels = new Set(members.map((c) => (c.density ? `${c.material ?? "Unnamed material"}, ${show(c.density, 0)} kg/m³` : "Unknown")));
  const fromStep = members.every((c) => c.densityFrom === "step");
  const [custom, setCustom] = useState(false);
  // The menu shows what is set now, so that a choice is visible after it is made.
  const known = MATERIALS.findIndex(([name, density]) => members.every((c) => c.material === name && c.density === density));
  const chosen = custom ? "custom" : known >= 0 ? String(known) : labels.size === 1 && labels.has("Unknown") ? "" : "current";
  const [typing, setTyping] = useState(false);
  const change = (fn: (l: typeof link) => void) => edit((m) => fn(m.links.find((l) => l.id === id)!));
  const setMaterial = (name: string, density: number) => edit((m) => { for (const c of members) m.materials[c.id] = { name, density }; });
  const inertiaLabels = ["Ixx", "Ixy", "Ixz", "Iyy", "Iyz", "Izz"];
  const manual = link.inertial;
  const startManual = () => change((l) => { l.inertial = { mass: body.mass!, com: body.com!, inertia: body.inertia! }; });
  const factor = metric ? 1 : 1000;

  return (
    <div className="columns">
      <div>
        <Rename state={state} id={id} edit={edit} />
        <div className="group-head"><h3>Collision shape</h3></div>
        <select value={link.collision} aria-label="Collision shape" onChange={(e) => change((l) => { l.collision = e.target.value as Collision; })}>
          <option value="hull">One convex hull</option>
          <option value="hulls">One convex hull per part</option>
          <option value="box">Box</option>
          <option value="cylinder">Cylinder</option>
          <option value="mesh">Exact mesh (slow in simulation)</option>
          <option value="none">None</option>
        </select>
        <p className="hint">{link.components.length} part{link.components.length > 1 ? "s" : ""} in this link. Convex shapes are fast and stable in simulation, but fill holes and concave areas. Turn on "Collision" above the 3D view to see them.</p>
      </div>
      <div>
        <div className="group-head"><h3>Material of {scope.length ? `${scope.length} selected part${scope.length > 1 ? "s" : ""}` : group.length > 1 ? `${group.length} selected links` : "all parts"}</h3></div>
        {fromStep && <p className="hint">From the STEP file</p>}
        <select value={chosen} aria-label="Choose a material" disabled={!!manual} onChange={(e) => {
          setCustom(e.target.value === "custom");
          if (e.target.value === "custom") return;
          if (e.target.value === "reset") return edit((m) => { for (const c of members) delete m.materials[c.id]; });
          const [name, density] = MATERIALS[Number(e.target.value)];
          setMaterial(name, density);
        }}>
          <option value="" disabled>Choose a material…</option>
          {chosen === "current" && <option value="current" disabled>{labels.size > 1 ? `${labels.size} different materials` : [...labels][0]}</option>}
          {MATERIALS.map(([name, density], i) => <option key={name} value={i}>{name}, {density} kg/m³</option>)}
          <option value="custom">Other density…</option>
          <option value="reset">Use what the STEP file says</option>
        </select>
        {custom && <Field numeric label="Density" unit="kg/m³" value="" placeholder="e.g. 2700"
          onCommit={(t) => { if (Number(t) > 0) { setCustom(false); setMaterial("Custom", Number(t)); } }} />}
        <Field numeric label="Measured mass (optional)" unit="kg" value={link.mass === null ? "" : show(link.mass, 6)} placeholder="from density"
          onCommit={(t) => change((l) => { l.mass = t === "" ? null : Number(t); })} />
        <p className="hint">For the whole link, in kg: 10 g is 0.01. It replaces the computed mass.</p>
      </div>
      <div>
        <div className="group-head"><h3>Inertial</h3>
          {manual ? <button onClick={() => change((l) => { l.inertial = null; })}>Compute from CAD</button>
            : <button onClick={() => (body.missing ? setTyping(true) : startManual())}>Type values</button>}
        </div>
        {typing && !manual ? (
          <InertialForm labels={inertiaLabels} factor={factor} unit={metric ? "m" : "mm"} onCancel={() => setTyping(false)}
            onSave={(inertial) => { setTyping(false); change((l) => { l.inertial = inertial; }); }} />
        ) : manual ? (
          <>
            <Field numeric label="Mass" unit="kg" value={show(manual.mass, 6)} onCommit={(t) => Number(t) > 0 && change((l) => { l.inertial!.mass = Number(t); })} />
            <div className="triple">{["X", "Y", "Z"].map((l, i) => (
              <Field key={l} numeric label={`CoM ${l}, ${metric ? "m" : "mm"}`} value={show(manual.com[i] * factor, 6)}
                onCommit={(t) => t && change((k) => { k.inertial!.com[i] = Number(t) / factor; })} />
            ))}</div>
            <div className="triple">{inertiaLabels.map((l, i) => (
              <Field key={l} numeric label={l} value={String(Number(manual.inertia[i].toPrecision(7)))} onCommit={(t) => t && change((k) => { k.inertial!.inertia[i] = Number(t); })} />
            ))}</div>
            <p className="hint">In the link frame. Inertia about the centre of mass, in kg·m².</p>
          </>
        ) : body.missing ? (
          body.missing === "no_density" ? (
            <p className="hint todo">No mass yet: the density of {body.components!.length === 1 ? "one part" : `${body.components!.length} parts`} is unknown. Choose a material or enter a measured mass.</p>
          ) : (
            <>
              <SurfaceParts state={state} edit={edit} only={body.components} />
              <p className="hint todo">Best: weigh it and enter the measured mass on the left.</p>
            </>
          )
        ) : (
          <dl className="numbers">
            <dt>Mass</dt><dd>{Number(body.mass!.toPrecision(5))} kg</dd>
            <dt>Centre of mass</dt><dd>{body.com!.map((v) => show(v * factor, metric ? 5 : 2)).join(", ")} {metric ? "m" : "mm"}</dd>
            {inertiaLabels.map((l, i) => [0, 3, 5].includes(i) && [<dt key={l}>{l}</dt>, <dd key={`${l}v`}>{body.inertia![i].toExponential(3)} kg·m²</dd>])}
            {body.assumption && <><dt>Assumption</dt><dd className="text">{body.assumption}</dd></>}
          </dl>
        )}
      </div>
    </div>
  );
}

/** All ten numbers are needed before anything reaches the URDF. */
function InertialForm(props: {
  labels: string[]; factor: number; unit: string; onCancel: () => void;
  onSave: (value: { mass: number; com: Vec3; inertia: number[] }) => void;
}) {
  const [text, setText] = useState<string[]>(Array(10).fill(""));
  const numbers = text.map((t) => (t.trim() === "" ? NaN : Number(t.replace(",", "."))));
  const ready = numbers.every(Number.isFinite) && numbers[0] > 0;
  const field = (index: number, label: string, unit?: string) => (
    <Field key={label} numeric label={label} unit={unit} value={text[index]} placeholder="required"
      onCommit={(t) => setText((old) => old.map((v, i) => (i === index ? t : v)))} />
  );
  return (
    <>
      {field(0, "Mass", "kg")}
      <div className="triple">{["X", "Y", "Z"].map((l, i) => field(1 + i, `CoM ${l}`, props.unit))}</div>
      <div className="triple">{props.labels.map((l, i) => field(4 + i, l))}</div>
      <p className="hint">In the link frame. Inertia about the centre of mass, in kg·m².</p>
      <button className="primary" disabled={!ready} onClick={() => props.onSave({
        mass: numbers[0], com: numbers.slice(1, 4).map((v) => v / props.factor) as Vec3, inertia: numbers.slice(4),
      })}>Use these values</button>{" "}
      <button onClick={props.onCancel}>Cancel</button>
    </>
  );
}
