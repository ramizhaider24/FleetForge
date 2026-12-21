import type { ReactNode } from "react";

export interface Bar { label: string; value: number; color?: string }

/** Horizontal bar chart: accessible (role=img + table-equivalent text) and theme-aware. */
export function BarChart({ title, unit = "", bars, fmt }: { title: string; unit?: string; bars: Bar[]; fmt?: (v: number) => string }) {
  const max = Math.max(1e-9, ...bars.map((b) => b.value)), f = fmt ?? ((v: number) => (Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2)));
  return (
    <figure className="chart" role="img" aria-label={`${title}: ${bars.map((b) => `${b.label} ${f(b.value)}${unit}`).join(", ")}`}>
      <figcaption>{title}</figcaption>
      {bars.map((b, i) => (
        <div className="barrow" key={b.label}>
          <span className="barlabel">{b.label}</span>
          <span className="bartrack"><span className="barfill" style={{ width: `${Math.max(1, (b.value / max) * 100)}%`, background: b.color ?? `var(--c${(i % 5) + 1})` }} /></span>
          <span className="barval">{f(b.value)}{unit}</span>
        </div>
      ))}
    </figure>
  );
}

/** Minimal markdown renderer for our own generated result files: headings, pipe tables, paragraphs. */
export function MdTables({ text }: { text: string }) {
  const out: ReactNode[] = []; const lines = text.split("\n"); let i = 0, k = 0;
  while (i < lines.length) {
    const l = lines[i];
    if (l.startsWith("|") && lines[i + 1]?.match(/^\|[-| :]+\|\s*$/)) {
      const cells = (s: string) => s.replace(/^\||\|\s*$/g, "").split("|").map((c) => c.trim());
      const head = cells(l); const rows: string[][] = []; i += 2;
      while (i < lines.length && lines[i].startsWith("|")) rows.push(cells(lines[i++]));
      out.push(<div className="scrollx" key={k++}><table><thead><tr>{head.map((h, j) => <th key={j}>{h}</th>)}</tr></thead><tbody>{rows.map((r, a) => <tr key={a}>{r.map((c, j) => <td key={j}>{c}</td>)}</tr>)}</tbody></table></div>);
    } else if (l.startsWith("#")) { out.push(<h3 key={k++}>{l.replace(/^#+\s*/, "")}</h3>); i++; }
    else if (l.trim()) { out.push(<p className="note" key={k++}>{l}</p>); i++; }
    else i++;
  }
  return <div className="md">{out}</div>;
}

export function parseMdTable(text: string, header: string): string[][] | null {
  const lines = text.split("\n"); const idx = lines.findIndex((l) => l.startsWith("|") && l.includes(header)); if (idx < 0) return null;
  const rows: string[][] = []; for (let i = idx + 2; i < lines.length && lines[i].startsWith("|"); i++) rows.push(lines[i].replace(/^\||\|\s*$/g, "").split("|").map((c) => c.trim()));
  return rows;
}
