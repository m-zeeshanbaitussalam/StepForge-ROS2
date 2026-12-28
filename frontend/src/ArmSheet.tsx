import { HIDDEN, VISIBLE } from "./armDrawing";

/** Side view of the example robot. The outlines come from its STEP file; the dimensions are its real joint positions. */
export function ArmSheet() {
  const centre = (x: number, y: number, r: number) => <path className="centre-line" d={`M${x - r} ${y}h${2 * r}M${x} ${y - r}v${2 * r}`} />;
  const tick = (x: number, y: number) => <path className="dim" d={`M${x - 4} ${y + 4}l8 -8`} />;
  return (
    <svg className="arm-sheet" viewBox="-104 -30 560 520" role="img" aria-label="Technical drawing of the example robot arm, with its joints and dimensions">
      <path className="hidden-line" d={HIDDEN} />
      <path className="outline" d={VISIBLE} />
      <path className="ground" d="M-24 451H252" />
      {centre(110, 26, 40)}{centre(110, 276, 40)}
      <path className="dim" d="M66 26H-66M66 276H-66M-10 451H-66M-56 26V451" />
      {tick(-56, 26)}{tick(-56, 276)}{tick(-56, 451)}
      <text x="-66" y="156" textAnchor="end">250</text><text x="-66" y="369" textAnchor="end">175</text>
      <path className="dim" d="M136 262L206 226H214M128 408" />
      <text x="220" y="231">shoulder, turns about Y</text>
      <path className="dim" d="M126 40L196 92H204" />
      <text x="210" y="97">elbow, turns about Y</text>
      <path className="dim" d="M168 361L206 338H214" />
      <text x="220" y="343">turret, turns about Z</text>
    </svg>
  );
}
