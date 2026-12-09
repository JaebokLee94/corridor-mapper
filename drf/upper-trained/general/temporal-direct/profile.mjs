// Paired reflection evidence and the local map. One row per metre on the upper wall.
export function profileFeatures(view, n, route) {
  const y = view.baseline;
  return y.map((b, x) => {
    const c = view.cols[x],
      valid = Number.isFinite(b);
    const rel = (v) => (valid && Number.isFinite(v) ? Math.min(4, Math.max(-4, (v - b) / 4)) : 0);
    const row = [
      Number(valid),
      Number(n === 10),
      Number(route === 'straight'),
      Number(route === 'random'),
      valid ? b / 35 : 0,
    ];
    for (const h of [c?.env, c?.tan, c?.plane]) {
      row.push(
        Math.log1p(h?.total ?? 0) / 5,
        rel(h?.peak),
        rel(h?.q[1]),
        rel(h?.q[4]),
        rel(h?.q[5]),
      );
    }
    for (const i of [-8, -3, -1, 1, 3, 8]) row.push(rel(y[x + i]));
    return row;
  });
}
export function policy(n) {
  return n === 3
    ? { pose: 1, echo: 0.22, transport: 0.65, map: 0.32, gain: 0.82 }
    : { pose: 1, echo: 0.2, transport: 0, map: 0, gain: 0.9 };
}
