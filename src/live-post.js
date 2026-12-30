// Worker 端：求解器以 progress({ frame }) 回報每一步；摘要每步都送，完整欄位最多每 0.3 秒一次
export function livePoster(send) {
  let t = 0;
  return (p) => {
    if (!p.frame) return send(p);
    const { frame: s, ...rest } = p;
    const point = s.insert ? { stroke: s.insert.stroke, force: s.insert.force, maxVM: s.maxVM }
      : s.T ? { time: s.time, T: true, Tmax: s.Tmax }
        : s.time != null ? { time: s.time, maxVM: s.maxVM } : { lambda: s.lambda, maxVM: s.maxVM };
    const now = Date.now();
    if (now - t < 300) return send({ ...rest, point });
    t = now;
    return send({ ...rest, point, frame: s.T ? { T: s.T } : { u: s.u, vm: s.vm, ball: s.ball } });
  };
}
