import { useEffect, useState, type ReactNode } from "react";

/** Text input that commits on Enter or blur and returns to the last value on Escape. */
export function Field(props: {
  value: string; onCommit: (value: string) => void; label?: string; placeholder?: string; unit?: string;
  numeric?: boolean; wide?: boolean; ariaLabel?: string; missing?: boolean;
}) {
  const [text, setText] = useState(props.value);
  useEffect(() => setText(props.value), [props.value]);
  const bad = props.numeric && text.trim() !== "" && !Number.isFinite(Number(text.replace(",", ".")));
  const commit = () => {
    const next = props.numeric ? text.trim().replace(",", ".") : text.trim();
    if (bad) setText(props.value);
    else if (next !== props.value) props.onCommit(next);
  };
  return (
    <label className={`field${props.wide ? " wide" : ""}${bad || props.missing ? " bad" : ""}`}>
      {props.label && <span className="field-label">{props.label}</span>}
      <span className="field-box">
        <input value={text} placeholder={props.placeholder} aria-label={props.ariaLabel ?? props.label} spellCheck={false}
          inputMode={props.numeric ? "decimal" : undefined} className={props.numeric ? "num" : ""}
          onChange={(e) => setText(e.target.value)} onBlur={commit}
          onKeyDown={(e) => {
            if (e.key === "Enter") e.currentTarget.blur();
            if (e.key === "Escape") { setText(props.value); e.stopPropagation(); }
          }} />
        {props.unit && <span className="unit">{props.unit}</span>}
      </span>
    </label>
  );
}

const PATHS: Record<string, ReactNode> = {
  eye: <><path d="M1.5 8S4 3.5 8 3.5 14.5 8 14.5 8 12 12.5 8 12.5 1.5 8 1.5 8Z" /><circle cx="8" cy="8" r="2" /></>,
  hidden: <><path d="M1.5 8S4 3.5 8 3.5 14.5 8 14.5 8 12 12.5 8 12.5 1.5 8 1.5 8Z" opacity=".35" /><path d="M3 13 13 3" /></>,
  chevron: <path d="m6 4 4 4-4 4" />,
  undo: <path d="M6 3 2.5 6.5 6 10M3 6.5h6.5a4 4 0 0 1 0 8H7" />,
  redo: <path d="m10 3 3.5 3.5L10 10M13 6.5H6.5a4 4 0 0 0 0 8H9" />,
  gear: <><circle cx="8" cy="8" r="2.2" /><path d="M8 1.5v2M8 12.5v2M1.5 8h2M12.5 8h2M3.4 3.4l1.4 1.4M11.2 11.2l1.4 1.4M3.4 12.6l1.4-1.4M11.2 4.8l1.4-1.4" /></>,
  close: <path d="m4 4 8 8M12 4l-8 8" />,
  fixed: <path d="M3 3h10v10H3zM3 13 13 3" />,
  revolute: <><circle cx="8" cy="8" r="1.4" /><path d="M3 11.5A6 6 0 1 1 13 11.5M13 11.5l.6-3M13 11.5l-2.9-.7" /></>,
  continuous: <><circle cx="8" cy="8" r="1.4" /><circle cx="8" cy="8" r="6" /></>,
  prismatic: <><path d="M2 8h12M4.5 5.5 2 8l2.5 2.5M11.5 5.5 14 8l-2.5 2.5" /></>,
  base: <path d="M8 2v7M4 9h8M2.5 14l2-5M7 14l2-5M11.5 14l2-5" />,
  part: <path d="m8 1.8 5.5 3v6.4L8 14.2l-5.5-3V4.8zM2.5 4.8 8 8l5.5-3.2M8 8v6.2" />,
  target: <><circle cx="8" cy="8" r="4.5" /><path d="M8 1v4M8 11v4M1 8h4M11 8h4" /></>,
};

export function Icon({ name, size = 16 }: { name: string; size?: number }) {
  return (
    <svg className={`icon icon-${name}`} width={size} height={size} viewBox="0 0 16 16" fill="none" stroke="currentColor"
      strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">{PATHS[name]}</svg>
  );
}

export function Dialog({ title, onClose, children }: { title: string; onClose: () => void; children: ReactNode }) {
  useEffect(() => {
    const key = (e: KeyboardEvent) => e.key === "Escape" && onClose();
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [onClose]);
  return (
    <div className="veil" onMouseDown={(e) => e.target === e.currentTarget && onClose()}>
      <section className="dialog" role="dialog" aria-modal="true" aria-label={title}>
        <header><h2>{title}</h2><button className="quiet" onClick={onClose} aria-label="Close"><Icon name="close" /></button></header>
        {children}
      </section>
    </div>
  );
}
