import { useState } from "react";
import type { Edit } from "./App";
import { MATERIALS } from "./Inspector";
import type { Issue, State } from "./types";
import { Icon } from "./ui";

interface Group { key: string; level: Issue["level"]; title: string; help?: string; items: Issue[] }

/** Repeated messages become one row, so that no other problem is pushed out of sight. */
export function groupIssues(issues: Issue[]): Group[] {
  const out = new Map<string, Group>();
  const rank = (i: Issue) => ({ error: 0, warning: 1, info: 2 })[i.level] * 10 + (i.code === "unconfirmed" ? 0 : i.code === "no_inertial" ? 1 : 2);
  for (const issue of [...issues].sort((a, b) => rank(a) - rank(b))) {
    const collect = issue.code === "no_inertial" || issue.code === "unconfirmed";
    const key = collect ? issue.code : `${issue.code}${issue.message}${issue.line}`;
    if (!out.has(key)) out.set(key, { key, level: issue.level, title: issue.message, items: [] });
    out.get(key)!.items.push(issue);
  }
  for (const group of out.values()) {
    const n = group.items.length;
    if (group.key === "no_inertial") {
      group.title = n === 1 ? `'${group.items[0].element}' has no mass` : `${n} links have no mass`;
      group.help = "This is fine for RViz. A simulator such as Gazebo needs the mass. Choose a material or type a measured mass.";
    }
    if (group.key === "unconfirmed") {
      group.title = n === 1 ? `Joint '${group.items[0].element}' is not confirmed` : `${n} joints are not confirmed`;
      group.help = "Until you choose how they move, they are exported as fixed and the links do not move.";
    }
  }
  return [...out.values()];
}

export function MaterialForAll({ state, edit }: { state: State; edit: Edit }) {
  const unknown = state.components.filter((c) => !c.density);
  if (!unknown.length) return null;
  return (
    <select value="" aria-label="Set one material for all parts without density" onChange={(e) => {
      const [name, density] = MATERIALS[Number(e.target.value)];
      edit((m) => { for (const c of unknown) m.materials[c.id] = { name, density }; });
    }}>
      <option value="" disabled>Set one material for {unknown.length === 1 ? "this part" : `all ${unknown.length} parts`}…</option>
      {MATERIALS.map(([name, density], i) => <option key={name} value={i}>{name}, {density} kg/m³</option>)}
    </select>
  );
}

/** Material needs a volume. Parts that are only surfaces have none until the user accepts a stand-in. */
export function SurfaceParts({ state, edit, only }: { state: State; edit: Edit; only?: string[] }) {
  const parts = state.components.filter((c) => !c.solid && !state.model.estimated.includes(c.id) && (!only || only.includes(c.id)));
  if (!parts.length) return null;
  const one = parts.length === 1;
  return (
    <div className="surface">
      <span>{one ? `'${parts[0].name}' is a hollow surface in the CAD, not a solid` : `${parts.length} parts are hollow surfaces in the CAD, not solids`}, so a material alone gives no mass.</span>
      <button onClick={() => edit((m) => { m.estimated = [...m.estimated, ...parts.map((c) => c.id)]; })}>
        Use {one ? "its" : "their"} filled outer shape</button>
      <span className="muted">This is an estimate, and usually too heavy. A measured mass is better.</span>
    </div>
  );
}

export function fixAll(edit: Edit) {
  edit((m) => { for (const j of m.joints) if (!j.confirmed) { j.type = "fixed"; j.confirmed = true; } });
}

export function IssueList({ issues, state, edit, onOpen, explain = false }: {
  issues: Issue[]; state: State; edit: Edit; onOpen: (issue: Issue) => void; explain?: boolean;
}) {
  const [open, setOpen] = useState<Set<string>>(new Set());
  const toggle = (key: string) => setOpen((old) => { const next = new Set(old); if (!next.delete(key)) next.add(key); return next; });
  return (
    <ul className="issues">
      {groupIssues(issues).map((g) => (
        <li key={g.key} className={g.level}>
          {g.items.length === 1 ? (
            <button onClick={() => onOpen(g.items[0])}>{g.title}{g.items[0].line && !g.help ? <span className="muted"> line {g.items[0].line}</span> : null}</button>
          ) : (
            <button aria-expanded={open.has(g.key)} onClick={() => toggle(g.key)}>
              {g.title}<span className={`twist${open.has(g.key) ? " open" : ""}`}><Icon name="chevron" size={11} /></span>
            </button>
          )}
          {g.items.length > 1 && open.has(g.key) && (
            <div className="issue-items">{g.items.map((i, k) => <button key={k} onClick={() => onOpen(i)}>{i.element ?? i.message}</button>)}</div>
          )}
          {explain && g.help && <p className="hint">{g.help}</p>}
          {explain && g.key === "no_inertial" && <><SurfaceParts state={state} edit={edit} /><MaterialForAll state={state} edit={edit} /></>}
          {explain && g.key === "unconfirmed" && (
            <span className="mini">
              <button onClick={() => onOpen(g.items[0])}>Set the first one</button>
              <button onClick={() => fixAll(edit)}>Confirm {g.items.length === 1 ? "it" : "all"} as fixed</button>
            </span>
          )}
        </li>
      ))}
    </ul>
  );
}
