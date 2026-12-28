import { lazy, Suspense, useState } from "react";
import { Guard } from "./Guard";
import { Landing } from "./Landing";
import type { Model } from "./types";

export interface Selection { links: string[]; components: string[] }
/** `packageOnly` is for settings that do not change the URDF: they keep hand-written text and stay out of undo. */
export type Edit = (change: (model: Model) => void, packageOnly?: boolean) => void;
export type Act = (name: string, args: object) => void;

// The 3D view and the editor are large, so the start page does not wait for them.
const Workspace = lazy(() => import("./Workspace"));

export default function App() {
  const [project, setProject] = useState<string | null>(() => location.hash.slice(1) || null);
  const open = (id: string | null) => { history.replaceState(null, "", id ? `#${id}` : location.pathname); setProject(id); };
  if (!project) return <Landing onReady={open} />;
  return (
    <Guard>
      <Suspense fallback={<main className="landing"><p className="muted">Loading…</p></main>}>
        <Workspace key={project} id={project} onClose={() => open(null)} />
      </Suspense>
    </Guard>
  );
}
