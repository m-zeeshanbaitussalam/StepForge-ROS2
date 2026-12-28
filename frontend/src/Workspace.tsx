import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api, saveAs } from "./api";
import type { Act, Edit, Selection } from "./App";
import { Mark } from "./Brand";
import { Editor } from "./Editor";
import { applyAxis, Inspector } from "./Inspector";
import { IssueList } from "./Issues";
import { Settings } from "./Settings";
import { TitleBlock } from "./TitleBlock";
import { Tree } from "./Tree";
import type { Cad, Issue, Model, State, Vec3 } from "./types";
import { Dialog, Icon } from "./ui";
import { parseUrdf } from "./urdf";
import { Viewer, type Picked, type ViewOptions } from "./viewer";


function createViewer(...args: ConstructorParameters<typeof Viewer>): Viewer {
  try {
    return new Viewer(...args);
  } catch {
    throw new Error("The 3D view could not start, because WebGL is not available. Turn on hardware acceleration in the browser settings, or use another browser.");
  }
}

/** CAD origins are often far from the robot. Say so instead of showing it in mid-air. */
function offGround(state: State): string | null {
  const low = Math.min(...state.components.map((c) => c.bbox[0][2]));
  const high = Math.max(...state.components.map((c) => c.bbox[1][2]));
  if (low > (high - low) * 0.05) return `The robot is ${Math.round(low * 1000)} mm above the ground, because of the origin in the CAD file.`;
  if (high < 0) return "The robot is below the ground, because of the origin in the CAD file.";
  return null;
}

const NONE: Selection = { links: [], components: [] };
const VIEWS: [string, Vec3][] = [["Iso", [1, -1.25, 0.75]], ["Front", [1, 0, 0]], ["Side", [0, -1, 0]], ["Top", [0, -0.001, 1]]];

export default function Workspace({ id, onClose }: { id: string; onClose: () => void }) {
  const [state, setState] = useState<State | null>(null);
  const [cad, setCad] = useState<Cad | null>(null);
  const [failure, setFailure] = useState<string | null>(null);
  const [toast, setToast] = useState<{ text: string; bad: boolean } | null>(null);
  const [selection, setSelection] = useState<Selection>(NONE);
  const [hidden, setHidden] = useState<Set<string>>(new Set());
  const [options, setOptions] = useState<ViewOptions>({ drawing: true, edges: true, frames: false, collisions: false, ghost: false });
  const [values, setValues] = useState<Record<string, number>>({});
  const [draft, setDraft] = useState<string | null>(null);
  const [draftIssues, setDraftIssues] = useState<Issue[]>([]);
  const [picking, setPicking] = useState(false);
  const [metric, setMetric] = useState(false);
  const [settings, setSettings] = useState(false);
  const [exporting, setExporting] = useState(false);
  const [review, setReview] = useState(false);
  const [lost, setLost] = useState<string[]>([]);
  const [undo, setUndo] = useState<Model[]>([]);
  const [redo, setRedo] = useState<Model[]>([]);
  const [hover, setHover] = useState<{ id: string; x: number; y: number } | null>(null);
  const [reveal, setReveal] = useState<{ line: number; key: number } | null>(null);
  const [discard, setDiscard] = useState(false);
  const host = useRef<HTMLDivElement>(null);
  const viewer = useRef<Viewer | null>(null);
  const current = useRef({ state, draft, selection, hidden });
  current.current = { state, draft, selection, hidden };
  const queue = useRef<Promise<unknown>>(Promise.resolve());

  const say = useCallback((text: string, bad = false) => setToast({ text, bad }), []);
  useEffect(() => {
    if (!toast) return;
    const timer = setTimeout(() => setToast(null), toast.bad ? 8000 : 4000);
    return () => clearTimeout(timer);
  }, [toast]);

  // ---------------------------------------------------------- loading

  useEffect(() => {
    let alive = true;
    Promise.all([api.state(id), api.cad(id), api.geometry(id)]).then(([s, c, buffer]) => {
      if (!alive) return;
      setCad(c);
      setState(s);
      const v = createViewer(host.current!, {
        onSelect: (component, add) => {
          const { state: now, selection: sel } = current.current;
          if (!component) return add ? undefined : setSelection(NONE);
          const owner = now!.model.links.find((l) => l.components.includes(component))!.id;
          if (!add) return setSelection({ links: [owner], components: [] });
          setSelection({ links: sel.links.includes(owner) ? sel.links.filter((l) => l !== owner) : [...sel.links, owner], components: [] });
        },
        onHover: (component, x, y) => setHover(component ? { id: component, x, y } : null),
        onPick: (picked) => pick.current(picked),
      });
      v.setCad(c, buffer, (file) => api.mesh(id, file));
      viewer.current = v;
      v.setRobot(s, parseUrdf(s.urdf)!);
      v.fit(VIEWS[0][1]);
    }).catch((e: Error) => alive && setFailure(e.message));
    return () => { alive = false; viewer.current?.dispose(); viewer.current = null; };
  }, [id]);

  // ---------------------------------------------------------- changing the model

  const accept = useCallback((next: State) => {
    current.current = { ...current.current, state: next, draft: null };
    setState(next);
    setDraft(null);
    setLost(next.onlyInText ?? []);
    const links = new Set(next.model.links.map((l) => l.id));
    setSelection((s) => ({
      links: s.links.filter((l) => links.has(l)), components: s.components,
    }));
  }, []);

  /** Runs changes one after the other. Unsaved text edits are applied first, so nothing is lost. */
  const mutate = useCallback((job: (now: State) => Promise<State>, remember = true, keepsText = false) => {
    queue.current = queue.current.then(async () => {
      try {
        let now = current.current.state!;
        if (current.current.draft !== null) {
          now = await api.writeText(id, current.current.draft);
          accept(now);
        }
        if (now.model.override && !keepsText) {
          const go = await new Promise<boolean>((resolve) => { answer.current = resolve; setDiscard(true); });
          setDiscard(false);
          if (!go) { setState({ ...now }); return; }
        }
        const before = now.model;
        const next = await job(now);
        accept(next);
        if (remember) { setUndo((u) => [...u.slice(-49), before]); setRedo([]); }
      } catch (e) {
        say((e as Error).message, true);
        setState((s) => (s ? { ...s } : s)); // put refused values back in the fields
      }
    });
  }, [accept, id, say]);
  const answer = useRef<(go: boolean) => void>(() => undefined);

  const edit: Edit = useCallback((change, packageOnly = false) => mutate((now) => {
    const model = structuredClone(now.model);
    change(model);
    return api.update(id, model);
  }, !packageOnly, packageOnly), [id, mutate]);
  const act: Act = useCallback((name, args) => mutate((_) => api.operate(id, name, args)), [id, mutate]);

  const step = (from: Model[], setFrom: typeof setUndo, setTo: typeof setUndo) => {
    const target = from[from.length - 1];
    if (!target) return;
    mutate(async (now) => {
      const next = await api.restore(id, { ...target, distro: now.model.distro, license: now.model.license, maintainer: now.model.maintainer });
      setFrom((s) => s.slice(0, -1));
      setTo((s) => [...s, now.model]);
      return next;
    }, false);
  };

  const pick = useRef<(picked: Picked) => void>(() => undefined);
  pick.current = (picked) => {
    const link = selection.links[selection.links.length - 1];
    const joint = state?.model.joints.find((j) => j.child === link);
    setPicking(false);
    if (!joint) return;
    edit((m) => applyAxis(m.joints.find((j) => j.id === joint.id)!, picked));
    say(picked.radius ? `Origin and axis taken from a Ø${Number((picked.radius * 2000).toFixed(2))} mm cylinder.` : "Origin and axis taken from the face you clicked.");
  };

  // ---------------------------------------------------------- URDF text

  const text = draft ?? state?.urdf ?? "";
  const issues = draft === null ? state?.issues ?? [] : draftIssues;
  const parsed = useMemo(() => (text ? parseUrdf(text) : null), [text]);

  useEffect(() => {
    if (state && parsed && viewer.current) viewer.current.setRobot(state, parsed);
  }, [state, parsed]);

  useEffect(() => {
    if (draft === null) return;
    const timer = setTimeout(() => {
      api.validate(id, draft).then((found) => current.current.draft === draft && setDraftIssues(found)).catch(() => undefined);
    }, 300);
    return () => clearTimeout(timer);
  }, [draft, id]);

  const applyText = () => {
    if (draft === null) return;
    const wanted = draft;
    queue.current = queue.current.then(async () => {
      try {
        const before = current.current.state!.model;
        const next = await api.writeText(id, wanted);
        accept(next);
        if (!before.override) { setUndo((u) => [...u.slice(-49), before]); setRedo([]); }
        say(next.model.override ? "Text saved. Some of it only exists in the text." : "Text applied. The panels now show these values.");
      } catch (e) { say((e as Error).message, true); }
    });
  };

  // ---------------------------------------------------------- appearance

  const activeName = state?.model.links.find((l) => l.id === selection.links[selection.links.length - 1])?.name ?? null;
  const highlighted = useMemo(() => new Set(selection.components.length ? selection.components
    : state?.model.links.filter((l) => selection.links.includes(l.id)).flatMap((l) => l.components) ?? []), [selection, state]);
  useEffect(() => { viewer.current?.setAppearance(highlighted, activeName, hidden, options); }, [highlighted, activeName, hidden, options, cad, parsed]);
  useEffect(() => { viewer.current?.setJointValues(values); }, [values, parsed]);
  useEffect(() => { viewer.current?.setPicking(picking); }, [picking]);
  useEffect(() => { setPicking(false); }, [selection]);

  const frame = state ? JSON.stringify(state.model.frame) : "";
  const lastFrame = useRef("");
  useEffect(() => {
    if (lastFrame.current && frame && frame !== lastFrame.current) viewer.current?.fit(VIEWS[0][1]);
    lastFrame.current = frame;
  }, [frame]);

  const show = (name: string | null, tag = "link") => {
    if (!name) return;
    const line = text.split("\n").findIndex((l) => l.includes(`<${tag} name="${name}"`)) + 1;
    if (line) setReveal({ line, key: Date.now() });
  };
  const select = useCallback((next: Selection) => setSelection(next), []);
  useEffect(() => {
    if (!activeName || !state) return;
    const joint = state.model.joints.find((j) => j.child === selection.links[selection.links.length - 1]);
    if (joint) show(joint.name, "joint"); else show(activeName);
  }, [activeName]);

  const openIssue = (issue: Issue) => {
    if (issue.line) setReveal({ line: issue.line, key: Date.now() });
    const model = state!.model;
    const link = model.links.find((l) => l.name === issue.element)?.id ?? model.joints.find((j) => j.name === issue.element)?.child;
    if (link) setSelection({ links: [link], components: [] });
  };

  useEffect(() => {
    const key = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement;
      if (target.closest("input, select, textarea, .cm-editor")) return;
      if (e.key === "Escape") { setPicking(false); setSelection(NONE); }
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") { e.preventDefault(); e.shiftKey ? step(redo, setRedo, setUndo) : step(undo, setUndo, setRedo); }
      if (e.key.toLowerCase() === "f" && !e.ctrlKey && !e.metaKey) viewer.current?.fit(undefined, highlighted.size ? highlighted : undefined);
    };
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  });

  // ---------------------------------------------------------- export

  const errors = issues.filter((i) => i.level === "error").length;
  const warnings = issues.filter((i) => i.level === "warning").length;
  const download = async () => {
    setExporting(true);
    try {
      if (current.current.draft !== null) accept(await api.writeText(id, current.current.draft));
      say(`${await api.download(id)} downloaded.`);
      setReview(false);
    } catch (e) { say((e as Error).message, true); }
    setExporting(false);
  };

  const downloadUrdf = async () => {
    if (errors) return setReview(true);
    try {
      if (current.current.draft !== null) accept(await api.writeText(id, current.current.draft));
      const { urdf, model } = current.current.state!;
      say(`${saveAs(new Blob([urdf], { type: "application/xml" }), `${model.robot}_${model.distro}.urdf`)} downloaded. The shapes are in the package, not in this file.`);
    } catch (e) { say((e as Error).message, true); }
  };

  if (failure) {
    return <main className="landing"><div className="landing-inner"><p className="error-box">{failure}</p><button onClick={onClose}>Back to the start</button></div></main>;
  }
  const confirmed = state?.model.joints.filter((j) => j.confirmed).length ?? 0;
  const total = state?.model.joints.length ?? 0;
  const hoverPart = hover && state?.components.find((c) => c.id === hover.id);
  const moved = Object.values(values).some((v) => v !== 0);

  return (
    <div className="app">
      <header className="top">
        <button className="brand" onClick={onClose} title="Open another STEP file"><Mark size={22} />StepForge</button>
        <span className="file" title={state?.source}>{state?.source}</span>
        <ol className="flow" aria-label="Progress">
          <li className="done">{state?.components.length ?? 0} parts</li>
          <li className="done">{state?.model.links.length ?? 0} links</li>
          <li className={confirmed === total ? "done" : "now"}>{confirmed} of {total} joints confirmed</li>
          <li className={errors ? "bad" : warnings ? "now" : "done"}>{errors ? `${errors} error${errors > 1 ? "s" : ""}` : warnings ? `${warnings} warning${warnings > 1 ? "s" : ""}` : "Checks passed"}</li>
        </ol>
        <span className="grow" />
        <button className="quiet" disabled={!undo.length} title="Undo (Ctrl+Z)" aria-label="Undo" onClick={() => step(undo, setUndo, setRedo)}><Icon name="undo" /></button>
        <button className="quiet" disabled={!redo.length} title="Redo (Ctrl+Shift+Z)" aria-label="Redo" onClick={() => step(redo, setRedo, setUndo)}><Icon name="redo" /></button>
        <button onClick={() => setSettings(true)} disabled={!state}><Icon name="gear" />Settings</button>
        {state && (
          <span className="distro"><span aria-hidden="true">ROS 2</span>
            <select value={state.model.distro} aria-label="ROS 2 version" title="The ROS 2 version that the package is made for"
              onChange={(e) => { const distro = e.target.value as Model["distro"]; edit((m) => { m.distro = distro; }, true); }}>
              <option value="humble">Humble</option><option value="jazzy">Jazzy</option>
            </select>
          </span>
        )}
        <button disabled={!state} title="Only the URDF text file, without the 3D meshes" onClick={downloadUrdf}>URDF file</button>
        <button className="primary" title="ZIP with the URDF, the 3D meshes and the launch files" disabled={!state || exporting} onClick={() => (errors || warnings ? setReview(true) : download())}>{exporting ? "Building…" : "Export package"}</button>
      </header>

      {state && cad ? <Tree {...{ state, cad, selection, hidden, select, setHidden, act }} /> : <aside className="panel tree" />}

      <main className="centre">
        <div className={`view${picking ? " picking" : ""}`} ref={host}>
          {!state && <div className="loading">Loading the robot…</div>}
          <div className="view-bar">
            <span className="seg">{VIEWS.map(([name, direction]) => <button key={name} onClick={() => viewer.current?.fit(direction)}>{name}</button>)}</span>
            <span className="seg">
              {([["edges", "Edges"], ["frames", "Frames"], ["collisions", "Collision"], ["ghost", "See-through"]] as [keyof ViewOptions, string][]).map(([key, label]) => (
                <button key={key} aria-pressed={options[key]} onClick={() => setOptions({ ...options, [key]: !options[key] })}>{label}</button>
              ))}
            </span>
            <span className="seg" role="group" aria-label="Look">
              <button aria-pressed={options.drawing} onClick={() => setOptions({ ...options, drawing: true })}>Drawing</button>
              <button aria-pressed={!options.drawing} onClick={() => setOptions({ ...options, drawing: false })}>CAD colours</button>
            </span>
            {moved && <button onClick={() => setValues({})}>Back to CAD pose</button>}
          </div>
          {state && <TitleBlock state={state} />}
          {state && !picking && offGround(state) && (
            <div className="float-note">
              <span>{offGround(state)}</span>
              <button className="primary" onClick={() => act("set_frame", { origin: "ground" })}>Put it on the ground</button>
            </div>
          )}
          {picking && <div className="banner">Click a hole or shaft to use its axis, or a face to use its normal. Esc cancels.</div>}
          {hoverPart && hover && (
            <div className="tip" style={{ left: hover.x + 14, top: hover.y + 12 }}>
              <b>{hoverPart.name}</b><span>{state!.model.links.find((l) => l.components.includes(hover.id))?.name}</span>
            </div>
          )}
        </div>
        {state && <Inspector {...{ state, selection, edit, act, metric, setMetric, values, setValues, picking, setPicking, select }} />}
      </main>

      <aside className="panel code">
        <div className="tabs">
          <span className="tabs-title">robot.urdf</span>
          {draft !== null && <span className="tag">edited</span>}
          <span className="grow" />
          {draft !== null ? (
            <>
              <button onClick={() => { setDraft(null); }}>Discard</button>
              <button className="primary" title="Ctrl+S" onClick={applyText} disabled={!parsed}>Apply</button>
            </>
          ) : state?.model.override && <button onClick={() => { queue.current = queue.current.then(() => api.discardText(id).then(accept)); }}>Return to generated text</button>}
        </div>
        {draft === null && state?.model.override && (
          <p className="note">This text contains changes that the panels cannot show{lost.length ? `: ${lost.slice(0, 4).join(", ")}${lost.length > 4 ? "…" : ""}` : ""}. It is exported as written.</p>
        )}
        {state && <Editor text={text} issues={issues} reveal={reveal} onApply={applyText}
          onChange={(t) => { setDraft(t === state.urdf ? null : t); setDraftIssues((old) => (draft === null ? state.issues : old)); }} />}
        <section className="checks" aria-label="Checks">
          <h3>Checks</h3>
          {state && (issues.length === 0 ? <p className="hint ok">No problems found.</p>
            : <IssueList issues={issues} state={state} edit={edit} onOpen={openIssue} />)}
        </section>
      </aside>

      {settings && state && <Settings state={state} edit={edit} act={act} onClose={() => setSettings(false)} />}
      {review && state && (
        <Dialog title={errors ? "Fix these errors first" : warnings ? "Ready to export, with open points" : "Ready to export"} onClose={() => setReview(false)}>
          <p className="prose">{errors
            ? "ROS 2 would reject this URDF, so the package cannot be built yet. Click a line to go to it."
            : warnings ? "The package will load in ROS 2 and RViz. These points are not errors. You can fix them here, or export now: they are also listed in the README."
              : "All points are solved."}</p>
          <IssueList explain issues={issues.filter((i) => i.level === (errors ? "error" : "warning"))} state={state} edit={edit}
            onOpen={(i) => { setReview(false); openIssue(i); }} />
          <footer>
            <button onClick={() => setReview(false)}>{errors ? "Close" : "Keep working"}</button>
            {!errors && <button className="primary" disabled={exporting} onClick={download}>{exporting ? "Building…" : warnings ? "Export anyway" : "Export"}</button>}
          </footer>
        </Dialog>
      )}
      {discard && (
        <Dialog title="Replace your manual URDF text?" onClose={() => answer.current(false)}>
          <p className="prose">Your text contains changes that the panels cannot represent{lost.length ? ` (${lost.slice(0, 6).join(", ")})` : ""}. Using the panels generates the text again without them.</p>
          <footer>
            <button onClick={() => answer.current(false)}>Keep my text</button>
            <button className="primary" onClick={() => answer.current(true)}>Replace it</button>
          </footer>
        </Dialog>
      )}
      {toast && <div className={`toast${toast.bad ? " bad" : ""}`} role={toast.bad ? "alert" : "status"}>{toast.text}</div>}
    </div>
  );
}
