import { useMemo, useState } from "react";
import type { Cad, State } from "./types";
import { Icon } from "./ui";
import type { Act, Selection } from "./App";

interface Props {
  state: State; cad: Cad; selection: Selection; hidden: Set<string>;
  select: (next: Selection) => void; setHidden: (next: Set<string>) => void; act: Act;
}

/** Long serial robots nest deeply, so the steps shrink and stop at some point. */
const indent = (depth: number) => Math.min(depth * 11, 88);

export function Tree(props: Props) {
  const { state, cad, selection, hidden, select, setHidden, act } = props;
  const { model } = state;
  const [tab, setTab] = useState<"links" | "cad">("links");
  const [query, setQuery] = useState("");
  const [open, setOpen] = useState<Set<string>>(new Set());
  const name = useMemo(() => new Map(state.components.map((c) => [c.id, c.name])), [state.components]);
  const needle = query.trim().toLowerCase();

  const toggleOpen = (id: string) => {
    const next = new Set(open);
    if (!next.delete(id)) next.add(id);
    setOpen(next);
  };
  const visibility = (ids: string[]) => {
    const off = ids.length > 0 && ids.every((c) => hidden.has(c));
    return (
      <button className="quiet eye" title={off ? "Show" : "Hide"} aria-label={off ? "Show" : "Hide"} onClick={(e) => {
        e.stopPropagation();
        const next = new Set(hidden);
        ids.forEach((c) => (off ? next.delete(c) : next.add(c)));
        setHidden(next);
      }}><Icon name={off ? "hidden" : "eye"} /></button>
    );
  };
  const pickLink = (id: string, add: boolean) => {
    if (!add) return select({ links: [id], components: [] });
    const links = selection.links.includes(id) ? selection.links.filter((l) => l !== id) : [...selection.links, id];
    select({ links, components: [] });
  };
  const pickComponent = (id: string, add: boolean) => {
    const owner = model.links.find((l) => l.components.includes(id))!.id;
    if (!add) return select({ links: [owner], components: [id] });
    const components = selection.components.includes(id) ? selection.components.filter((c) => c !== id) : [...selection.components, id];
    select({ links: [...new Set(components.map((c) => model.links.find((l) => l.components.includes(c))!.id))], components });
  };
  const componentRow = (id: string, depth: number) => (
    <div key={id} className={`row part${selection.components.includes(id) ? " on" : ""}`} style={{ paddingLeft: 10 + indent(depth) }}
      role="treeitem" aria-selected={selection.components.includes(id)} tabIndex={0}
      onClick={(e) => pickComponent(id, e.ctrlKey || e.metaKey || e.shiftKey)}
      onKeyDown={(e) => e.key === "Enter" && pickComponent(id, e.ctrlKey || e.shiftKey)}>
      <span className="twist" /><Icon name="part" size={13} /><span className="name" title={name.get(id)}>{name.get(id)}</span>
      {visibility([id])}
    </div>
  );

  const linkRows = (id: string, depth: number): React.ReactNode => {
    const link = model.links.find((l) => l.id === id)!;
    const joint = model.joints.find((j) => j.child === id);
    const matches = !needle || link.name.toLowerCase().includes(needle)
      || link.components.some((c) => name.get(c)!.toLowerCase().includes(needle));
    const expanded = open.has(id) || (!!needle && matches && !link.name.toLowerCase().includes(needle));
    const kind = joint ? joint.type : "base";
    return (
      <div key={id} role="group">
        {matches && (
          <div className={`row${selection.links.includes(id) ? " on" : ""}`} style={{ paddingLeft: 6 + indent(depth) }} role="treeitem"
            aria-selected={selection.links.includes(id)} tabIndex={0} onClick={(e) => pickLink(id, e.ctrlKey || e.metaKey || e.shiftKey)}
            onKeyDown={(e) => e.key === "Enter" && pickLink(id, e.ctrlKey || e.shiftKey)}>
            <button className={`quiet twist${expanded ? " open" : ""}`} aria-label={expanded ? "Collapse" : "Expand"}
              onClick={(e) => { e.stopPropagation(); toggleOpen(id); }}><Icon name="chevron" size={12} /></button>
            <span className={`kind ${kind}${joint && !joint.confirmed ? " todo" : ""}`}
              title={joint ? (joint.confirmed ? `${joint.type} joint` : "Joint not confirmed yet") : "Base link"}><Icon name={kind} size={14} /></span>
            <span className="name" title={link.name}>{link.name}</span>
            {visibility(link.components)}
          </div>
        )}
        {matches && expanded && link.components.filter((c) => !needle || link.name.toLowerCase().includes(needle) || name.get(c)!.toLowerCase().includes(needle)).map((c) => componentRow(c, depth + 1))}
        {model.joints.filter((j) => j.parent === id).map((j) => linkRows(j.child, depth + 1))}
      </div>
    );
  };

  const under = (id: string): string[] => {
    const node = cad.nodes[id];
    return node.component ? [node.component] : node.children.flatMap(under);
  };
  const cadRows = (id: string, depth: number): React.ReactNode => {
    const node = cad.nodes[id];
    if (node.component) return !needle || node.name.toLowerCase().includes(needle) ? componentRow(node.component, depth) : null;
    const members = under(id);
    if (needle && !members.some((c) => name.get(c)!.toLowerCase().includes(needle))) return null;
    const expanded = depth === 0 || !!needle || open.has(id);
    return (
      <div key={id} role="group">
        <div className="row" style={{ paddingLeft: 6 + indent(depth) }} role="treeitem" tabIndex={0}
          onClick={() => select({ links: [...new Set(members.map((c) => model.links.find((l) => l.components.includes(c))!.id))], components: members })}>
          <button className={`quiet twist${expanded ? " open" : ""}`} aria-label={expanded ? "Collapse" : "Expand"}
            onClick={(e) => { e.stopPropagation(); toggleOpen(id); }}><Icon name="chevron" size={12} /></button>
          <span className="name strong" title={node.name}>{node.name}</span><span className="count">{members.length}</span>
          {visibility(members)}
        </div>
        {expanded && node.children.map((c) => cadRows(c, depth + 1))}
      </div>
    );
  };

  const found = needle ? model.links.filter((l) => l.name.toLowerCase().includes(needle)).map((l) => l.id) : [];
  const chosen = selection.components;
  const targets = model.links.filter((l) => !chosen.length || !chosen.every((c) => l.components.includes(c)));
  return (
    <aside className="panel tree">
      <div className="tabs" role="tablist">
        <button role="tab" aria-selected={tab === "links"} onClick={() => setTab("links")}>Robot links <b>{model.links.length}</b></button>
        <button role="tab" aria-selected={tab === "cad"} onClick={() => setTab("cad")}>CAD parts <b>{state.components.length}</b></button>
      </div>
      <input className="search" placeholder="Find a link or part" aria-label="Find a link or part" value={query} onChange={(e) => setQuery(e.target.value)} />
      {needle && tab === "links" && found.length > 0 && (
        <div className="tree-note"><button className="link" onClick={() => select({ links: found, components: [] })}>Select {found.length === 1 ? "the matching link" : `all ${found.length} matching links`}</button></div>
      )}
      <div className="rows" role="tree">{tab === "links" ? linkRows(model.root, 0) : cadRows(cad.root, 0)}</div>
      {hidden.size > 0 && <div className="tree-note">{hidden.size} hidden <button className="link" onClick={() => setHidden(new Set())}>Show all</button></div>}
      <footer className="tree-actions">
        {chosen.length > 0 ? (
          <>
            <span className="muted">{chosen.length} part{chosen.length > 1 ? "s" : ""} selected</span>
            <button onClick={() => act("move", { components: chosen, link: null })}>Make a new link</button>
            <select value="" aria-label="Move the parts to a link" onChange={(e) => act("move", { components: chosen, link: e.target.value })}>
              <option value="" disabled>Move to link…</option>
              {targets.map((l) => <option key={l.id} value={l.id}>{l.name}</option>)}
            </select>
          </>
        ) : selection.links.length > 1 ? (
          <>
            <span className="muted">{selection.links.length} links selected</span>
            <button onClick={() => act("merge", { links: selection.links })}>Merge into one link</button>
            <button title="Each selected link joins the link it hangs from. Useful for screws and covers." onClick={() => act("absorb", { links: selection.links })}>Merge into parents</button>
          </>
        ) : selection.links.length === 1 && selection.links[0] !== model.root ? (
          <>
            <button title="These parts then move with the parent link" onClick={() => act("absorb", { links: selection.links })}>Merge into parent link</button>
            <span className="muted">Ctrl-click selects several.</span>
          </>
        ) : <span className="muted">Ctrl-click selects several links or parts.</span>}
      </footer>
    </aside>
  );
}
