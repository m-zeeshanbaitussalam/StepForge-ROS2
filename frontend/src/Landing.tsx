import { useCallback, useEffect, useRef, useState } from "react";
import { api, type Recent } from "./api";
import { ArmSheet } from "./ArmSheet";
import { Mark } from "./Brand";

type Phase = { step: "idle" } | { step: "upload" | "process"; fraction: number; message: string; name: string };

export function Landing({ onReady }: { onReady: (id: string) => void }) {
  const [phase, setPhase] = useState<Phase>({ step: "idle" });
  const [error, setError] = useState<string | null>(null);
  const [quality, setQuality] = useState("medium");
  const [recent, setRecent] = useState<Recent[]>([]);
  const [over, setOver] = useState(false);
  const input = useRef<HTMLInputElement>(null);
  const cancel = useRef<(() => void) | null>(null);

  const refresh = useCallback(() => { api.recent().then(setRecent).catch(() => setRecent([])); }, []);
  useEffect(refresh, [refresh]);

  const follow = async (id: string, name: string) => {
    let stop = false;
    cancel.current = () => { stop = true; api.remove(id).catch(() => undefined); };
    setPhase({ step: "process", fraction: 0, message: "Starting the CAD engine", name });
    while (!stop) {
      const status = await api.status(id);
      if (stop) break;
      if (status.state === "ready") return onReady(id);
      if (status.state === "error") {
        api.remove(id).catch(() => undefined);
        throw new Error(status.message);
      }
      setPhase({ step: "process", fraction: status.progress, message: status.message, name });
      await new Promise((r) => setTimeout(r, 350));
    }
    setPhase({ step: "idle" });
  };

  const run = async (job: () => Promise<void>) => {
    setError(null);
    try { await job(); } catch (e) { setError((e as Error).message); setPhase({ step: "idle" }); }
    refresh();
  };

  const open = (file: File | undefined) => file && run(async () => {
    if (!/\.(step|stp)$/i.test(file.name)) {
      throw new Error(`"${file.name}" is not a STEP file. In SolidWorks use File > Save As and choose STEP AP214 (*.step).`);
    }
    if (!file.size) throw new Error("This file is empty.");
    const size = `${(file.size / 1048576).toFixed(1)} MB`;
    setPhase({ step: "upload", fraction: 0, message: `Uploading ${size}`, name: file.name });
    const job = api.upload(file, quality, (fraction) => setPhase({ step: "upload", fraction, message: `Uploading ${size}`, name: file.name }));
    cancel.current = job.cancel;
    const { id } = await job.done;
    await follow(id, file.name);
  });

  const busy = phase.step !== "idle";
  return (
    <main className="start">
      <div className="start-main">
        <p className="start-brand"><Mark size={34} />StepForge-ROS2</p>
        <h1>Your CAD knows the shape. You add the motion.</h1>
        <p className="lead">StepForge-ROS2 converts SolidWorks/STEP assemblies into validated ROS 2 Humble &amp; Jazzy URDF packages with oriented collision geometry, exact solid inertia, and optional ros2_control hardware interfaces.</p>
        {busy ? (
          <div className="drop busy" role="status">
            <strong>{phase.name}</strong>
            <div className="bar"><i style={{ width: `${Math.round(phase.fraction * 100)}%` }} /></div>
            <span className="muted">{phase.message}, {Math.round(phase.fraction * 100)}%</span>
            <button onClick={() => cancel.current?.()}>Cancel</button>
          </div>
        ) : (
          <button className={`drop${over ? " over" : ""}`} onClick={() => input.current?.click()}
            onDragOver={(e) => { e.preventDefault(); setOver(true); }} onDragLeave={() => setOver(false)}
            onDrop={(e) => { e.preventDefault(); setOver(false); open(e.dataTransfer.files[0]); }}>
            <strong>Drop a STEP assembly here</strong>
            <span className="muted">or click to choose a .step or .stp file</span>
          </button>
        )}
        <input ref={input} type="file" accept=".step,.stp,.STEP,.STP" hidden
          onChange={(e) => { open(e.target.files?.[0]); e.target.value = ""; }} />
        {error && <p className="error-box" role="alert">{error}</p>}
        <div className="landing-row">
          <label>Mesh detail{" "}
            <select value={quality} onChange={(e) => setQuality(e.target.value)} disabled={busy}>
              <option value="low">Low, for very large assemblies</option>
              <option value="medium">Medium</option>
              <option value="high">High</option>
            </select>
          </label>
          <button className="link" disabled={busy} onClick={() => run(async () => follow((await api.sample()).id, "demo_arm.step"))}>
            Open the example robot
          </button>
        </div>
        <p className="hint advice">From SolidWorks: File &gt; Save As &gt; STEP AP214. Put everything that moves together into one subassembly first, because each top-level subassembly becomes a link. Your files stay on this computer.</p>
        {recent.length > 0 && !busy && (
          <section className="recent">
            <h2>Recent projects</h2>
            <ul>{recent.map((p) => (
              <li key={p.id}>
                <button className="link" onClick={() => onReady(p.id)}>{p.name}</button>
                <time>{new Date(p.created * 1000).toLocaleString()}</time>
                <button className="quiet small" onClick={() => api.remove(p.id).then(refresh)}>Delete</button>
              </li>
            ))}</ul>
          </section>
        )}
      </div>
      <figure className="start-sheet">
        <ArmSheet />
        <figcaption>The example robot, drawn from its STEP file. Dimensions in mm.</figcaption>
      </figure>
    </main>
  );
}
