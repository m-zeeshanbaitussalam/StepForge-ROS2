import type { Act, Edit } from "./App";
import type { State } from "./types";
import { Dialog, Field } from "./ui";

const UPS: [string, string][] = [["z", "Z (already ROS style)"], ["y", "Y (SolidWorks default)"], ["x", "X"], ["-z", "Z, upside down"], ["-y", "Y, upside down"], ["-x", "X, upside down"]];

export function Settings({ state, edit, act, onClose }: { state: State; edit: Edit; act: Act; onClose: () => void }) {
  const { model } = state;
  return (
    <Dialog title="Project settings" onClose={onClose}>
      <h3>Coordinate frame</h3>
      <div className="setting">
        <label htmlFor="up">Axis that points up in the CAD</label>
        <select id="up" value={model.frame.up} onChange={(e) => act("set_frame", { up: e.target.value })}>
          {UPS.map(([v, l]) => <option key={v} value={v}>{l}</option>)}
        </select>
        <p className="hint">ROS expects Z up. The robot turns in the 3D view when you change this; it should stand upright.</p>
      </div>
      <h3>Links</h3>
      <div className="setting">
        <label htmlFor="group">Start with one link per</label>
        <select id="group" value={model.grouping} onChange={(e) => {
          if (confirm("Regrouping starts over: joints and link names that you set are cleared. You can undo it.")) act("regroup", { mode: e.target.value });
        }}>
          <option value="subassembly">Top-level subassembly or part</option>
          <option value="part">Single part</option>
        </select>
      </div>
      <div className="setting">
        <label htmlFor="dummy">Dummy root link</label>
        <select id="dummy" value={model.dummyRoot} onChange={(e) => edit((m) => { m.dummyRoot = e.target.value; })}>
          <option value="">None</option><option value="base_footprint">base_footprint</option><option value="world">world (fixes the robot in Gazebo)</option>
        </select>
        <p className="hint">Avoids the KDL warning about a base link with inertia.</p>
      </div>
      <h3>ROS 2 package</h3>
      <div className="setting two">
        <Field label="Package name" value={model.package} onCommit={(v) => v && edit((m) => { m.package = v; })} />
        <Field label="Robot name" value={model.robot} onCommit={(v) => v && edit((m) => { m.robot = v; })} />
        <Field label="Maintainer" value={model.maintainer.name} onCommit={(v) => edit((m) => { m.maintainer.name = v; }, true)} />
        <Field label="Maintainer email" value={model.maintainer.email} onCommit={(v) => edit((m) => { m.maintainer.email = v; }, true)} />
      </div>
      <div className="setting">
        <label htmlFor="license">License of the package</label>
        <select id="license" value={model.license} onChange={(e) => edit((m) => { m.license = e.target.value; }, true)}>
          <option value="">Not decided yet</option>
          {["Apache-2.0", "BSD-3-Clause", "MIT", "Proprietary"].map((l) => <option key={l}>{l}</option>)}
        </select>
      </div>
      <div className="setting">
        <label htmlFor="format">Visual meshes</label>
        <select id="format" value={model.visualFormat} onChange={(e) => edit((m) => { m.visualFormat = e.target.value as "dae" | "stl"; })}>
          <option value="dae">DAE, keeps the colour of every part</option><option value="stl">STL, one colour per link</option>
        </select>
      </div>
      <div className="setting">
        <label htmlFor="ros2ctrl">
          <input id="ros2ctrl" type="checkbox" checked={Boolean(model.ros2Control)}
            onChange={(e) => edit((m) => { m.ros2Control = e.target.checked; })} />{" "}
          Export ros2_control hardware interfaces &amp; controllers.yaml
        </label>
        <p className="hint">Adds Gazebo Sim / Ignition hardware tags and JointTrajectoryController config for moving joints.</p>
      </div>
      <p className="hint">Source: {state.source}{state.header.system ? `, ${state.header.system}` : ""}{state.header.schema ? `, ${state.header.schema.split(" ")[0]}` : ""}</p>
    </Dialog>
  );
}
