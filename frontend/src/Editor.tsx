import { defaultKeymap, history, historyKeymap, indentWithTab } from "@codemirror/commands";
import { xml } from "@codemirror/lang-xml";
import { bracketMatching, foldGutter, HighlightStyle, indentOnInput, syntaxHighlighting } from "@codemirror/language";
import { lintGutter, setDiagnostics } from "@codemirror/lint";
import { highlightSelectionMatches, search, searchKeymap } from "@codemirror/search";
import { EditorState } from "@codemirror/state";
import { drawSelection, EditorView, highlightActiveLine, highlightActiveLineGutter, keymap, lineNumbers } from "@codemirror/view";
import { tags as t } from "@lezer/highlight";
import { useEffect, useRef } from "react";
import type { Issue } from "./types";

const colors = HighlightStyle.define([
  { tag: t.tagName, color: "#9fdcff" },
  { tag: t.attributeName, color: "#c6d9ee" },
  { tag: t.attributeValue, color: "#ffe08a" },
  { tag: [t.comment, t.processingInstruction], color: "#93b3d6", fontStyle: "italic" },
  { tag: t.angleBracket, color: "#7fa3cb" },
]);
const theme = EditorView.theme({
  "&": { height: "100%", fontSize: "12px", backgroundColor: "transparent", color: "#f2f7fd" },
  ".cm-scroller": { fontFamily: "'B612 Mono', monospace", lineHeight: "1.55" },
  ".cm-gutters": { backgroundColor: "transparent", color: "#7fa3cb", border: "none" },
  ".cm-activeLine, .cm-activeLineGutter": { backgroundColor: "#ffffff0a" },
  ".cm-cursor": { borderLeftColor: "#ffd45c" },
  "&.cm-focused .cm-selectionBackground, .cm-selectionBackground": { backgroundColor: "#2f6fb3 !important" },
  ".cm-panels": { backgroundColor: "#0f3160", color: "#f2f7fd" },
  ".cm-tooltip": { backgroundColor: "#1a477d", border: "1px solid #4a76ab" },
}, { dark: true });

interface Props { text: string; issues: Issue[]; onChange: (text: string) => void; onApply: () => void; reveal: { line: number; key: number } | null }

export function Editor({ text, issues, onChange, onApply, reveal }: Props) {
  const host = useRef<HTMLDivElement>(null);
  const view = useRef<EditorView | null>(null);
  const handlers = useRef({ onChange, onApply });
  handlers.current = { onChange, onApply };
  const silent = useRef(false);

  useEffect(() => {
    view.current = new EditorView({
      parent: host.current!,
      state: EditorState.create({
        doc: text,
        extensions: [
          lineNumbers(), foldGutter(), lintGutter(), history(), drawSelection(), indentOnInput(), bracketMatching(), highlightActiveLine(),
          highlightActiveLineGutter(), highlightSelectionMatches(), search({ top: true }), xml(), syntaxHighlighting(colors), theme,
          keymap.of([{ key: "Mod-s", preventDefault: true, run: () => { handlers.current.onApply(); return true; } },
            indentWithTab, ...defaultKeymap, ...historyKeymap, ...searchKeymap]),
          EditorView.contentAttributes.of({ "aria-label": "URDF code" }),
          EditorView.updateListener.of((u) => { if (u.docChanged && !silent.current) handlers.current.onChange(u.state.doc.toString()); }),
        ],
      }),
    });
    return () => view.current?.destroy();
  }, []);

  // New text from the server replaces only the part that differs, so the scroll position survives.
  useEffect(() => {
    const v = view.current!;
    const old = v.state.doc.toString();
    if (old === text) return;
    let start = 0;
    while (start < old.length && start < text.length && old[start] === text[start]) start++;
    let end = 0;
    while (end < old.length - start && end < text.length - start && old[old.length - 1 - end] === text[text.length - 1 - end]) end++;
    silent.current = true;
    v.dispatch({ changes: { from: start, to: old.length - end, insert: text.slice(start, text.length - end) } });
    silent.current = false;
  }, [text]);

  useEffect(() => {
    const v = view.current!;
    v.dispatch(setDiagnostics(v.state, issues.filter((i) => i.line && i.line <= v.state.doc.lines).map((i) => {
      const line = v.state.doc.line(i.line!);
      const from = line.from + (line.text.length - line.text.trimStart().length);
      return { from, to: line.to, severity: i.level, message: i.message };
    })));
  }, [issues, text]);

  useEffect(() => {
    const v = view.current!;
    if (!reveal || reveal.line > v.state.doc.lines) return;
    const line = v.state.doc.line(reveal.line);
    v.dispatch({ selection: { anchor: line.from }, effects: EditorView.scrollIntoView(line.from, { y: "start", yMargin: 40 }) });
  }, [reveal]);

  return <div className="editor" ref={host} />;
}
