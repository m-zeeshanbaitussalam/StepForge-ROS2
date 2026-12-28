import type { State } from "./types";

/** The title block of the sheet. Unlike a printed one it is always up to date. */
export function TitleBlock({ state }: { state: State }) {
  const { model } = state;
  const size = [0, 1, 2].map((k) => Math.max(...state.components.map((c) => c.bbox[1][k])) - Math.min(...state.components.map((c) => c.bbox[0][k])));
  const bodies = model.links.map((l) => state.inertials[l.id]);
  const missing = bodies.filter((b) => b.mass === undefined).length;
  const mass = bodies.reduce((sum, b) => sum + (b.mass ?? 0), 0);
  const moving = model.joints.filter((j) => j.type !== "fixed").length;
  const mm = (v: number) => (v * 1000).toFixed(v < 0.1 ? 1 : 0);
  return (
    <dl className="title-block" aria-label="Robot summary">
      <div className="wide"><dt>Robot</dt><dd className="big" title={model.robot}>{model.robot}</dd></div>
      <div className="wide"><dt>Size in mm, X × Y × Z</dt><dd>{size.map(mm).join(" × ")}</dd></div>
      <div><dt>Moving joints</dt><dd>{moving} of {model.joints.length}</dd></div>
      <div><dt>Mass</dt><dd className={missing ? "todo" : ""}>{missing ? `${missing} link${missing > 1 ? "s" : ""} missing` : `${Number(mass.toPrecision(4))} kg`}</dd></div>
    </dl>
  );
}
