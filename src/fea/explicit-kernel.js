// 顯式動力學的元素內力核心（單執行緒與多執行緒共用）
//   小應變：ε = B·u，σ = D(ε − εp)
//   大變形（Total Lagrangian）：F = I + ∂u/∂X，E = ½(FᵀF − I)，S = D(E − Ep)，P = F·S，
//     f_a = ∫ P·∇₀N_a dV₀；顯示用 Cauchy 應力 σ = F·S·Fᵀ / J
import { updateJ2, yieldAt } from './plasticity.js';

/** 最大主應力（Voigt：xx, yy, zz, xy, yz, zx） */
export function principalMax(s) {
  const [a, b, c, d, e, f] = s;
  const I1 = a + b + c, m = I1 / 3;
  const A = a - m, B = b - m, C = c - m;
  const J2 = (A * A + B * B + C * C) / 2 + d * d + e * e + f * f;
  if (J2 < 1e-30) return m;
  const J3 = A * (B * C - e * e) - d * (d * C - e * f) + f * (d * e - B * f);
  const r = Math.max(-1, Math.min(1, (J3 / 2) * Math.pow(3 / J2, 1.5)));
  return m + 2 * Math.sqrt(J2 / 3) * Math.cos(Math.acos(r) / 3);
}

/** 材料的預先計算量（λ、2μ） */
export function prepMats(mats) {
  for (const m of mats) { m.lam = (m.E0 ?? m.E) * m.nu / ((1 + m.nu) * (1 - 2 * m.nu)); m.mu2 = (m.E0 ?? m.E) / (1 + m.nu); m.rf = 1; }
  return mats;
}

/**
 * 計算元素 [e0, e1) 的內力，累加到 fint（呼叫端先清零）
 * c: { nen, ng, elems, elemPart, dNdx, wdet, mats, plastic, rate, nlgeom, u, dt, trackDmg,
 *      epsP, alpha, syGp, sigGp, epsPrev, rateGp, dmgGp }
 * 回傳 { maxRate, maxRf, minJ }
 */
export function elementForces(c, e0, e1, fint) {
  const { nen, ng, elems, elemPart, dNdx, wdet, mats, plastic, rate, nlgeom, u, dt, trackDmg, epsP, alpha, syGp, sigGp, epsPrev, rateGp, dmgGp } = c;
  const eps = c._eps || (c._eps = new Float64Array(6)), sig = c._sig || (c._sig = new Float64Array(6));
  const ep6 = c._ep6 || (c._ep6 = new Float64Array(6)), epOld = c._epo || (c._epo = new Float64Array(6));
  let maxRate = 0, maxRf = 1, minJ = Infinity;
  for (let e = e0; e < e1; e++) {
    const mat = mats[elemPart[e]], on = e * nen, lam = mat.lam, mu2 = mat.mu2, mu = mu2 / 2;
    for (let g = 0; g < ng; g++) {
      const gi = e * ng + g, b0 = gi * nen * 3, w = wdet[gi];
      // 位移梯度 H = ∂u/∂X（小應變只需對稱部分）
      let h00 = 0, h01 = 0, h02 = 0, h10 = 0, h11 = 0, h12 = 0, h20 = 0, h21 = 0, h22 = 0;
      let e0_, e1_, e2_, e3_, e4_, e5_;
      if (nlgeom) {
        for (let a = 0; a < nen; a++) {
          const p = 3 * elems[on + a], ux = u[p], uy = u[p + 1], uz = u[p + 2];
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2];
          h00 += ux * dx; h01 += ux * dy; h02 += ux * dz;
          h10 += uy * dx; h11 += uy * dy; h12 += uy * dz;
          h20 += uz * dx; h21 += uz * dy; h22 += uz * dz;
        }
        // Green–Lagrange（工程剪應變）：E = H_sym + ½HᵀH
        e0_ = h00 + 0.5 * (h00 * h00 + h10 * h10 + h20 * h20);
        e1_ = h11 + 0.5 * (h01 * h01 + h11 * h11 + h21 * h21);
        e2_ = h22 + 0.5 * (h02 * h02 + h12 * h12 + h22 * h22);
        e3_ = h01 + h10 + (h00 * h01 + h10 * h11 + h20 * h21);
        e4_ = h12 + h21 + (h01 * h02 + h11 * h12 + h21 * h22);
        e5_ = h02 + h20 + (h00 * h02 + h10 * h12 + h20 * h22);
      } else {
        e0_ = 0; e1_ = 0; e2_ = 0; e3_ = 0; e4_ = 0; e5_ = 0;
        for (let a = 0; a < nen; a++) {
          const p = 3 * elems[on + a], ux = u[p], uy = u[p + 1], uz = u[p + 2];
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2];
          e0_ += dx * ux; e1_ += dy * uy; e2_ += dz * uz;
          e3_ += dy * ux + dx * uy; e4_ += dz * uy + dy * uz; e5_ += dz * ux + dx * uz;
        }
      }
      if (rate && mat.csC > 0) {
        const o = gi * 6, d0 = e0_ - epsPrev[o], d1 = e1_ - epsPrev[o + 1], d2 = e2_ - epsPrev[o + 2];
        const dm = (d0 + d1 + d2) / 3;
        const deq = Math.sqrt((2 / 3) * ((d0 - dm) ** 2 + (d1 - dm) ** 2 + (d2 - dm) ** 2 + 0.5 * ((e3_ - epsPrev[o + 3]) ** 2 + (e4_ - epsPrev[o + 4]) ** 2 + (e5_ - epsPrev[o + 5]) ** 2)));
        epsPrev[o] = e0_; epsPrev[o + 1] = e1_; epsPrev[o + 2] = e2_; epsPrev[o + 3] = e3_; epsPrev[o + 4] = e4_; epsPrev[o + 5] = e5_;
        const r = (rateGp[gi] = 0.9 * rateGp[gi] + (0.1 * deq) / dt); // 濾波避免高頻雜訊
        mat.rf = Math.min(3, 1 + Math.pow(r / mat.csC, 1 / mat.csP)); // 倍率上限 ×3
        if (r > maxRate) maxRate = r;
        if (mat.rf > maxRf) maxRf = mat.rf;
      }
      const o6 = gi * 6;
      let s0, s1, s2, s3, s4, s5;
      {
        let a0 = e0_, a1 = e1_, a2 = e2_, a3 = e3_, a4 = e4_, a5 = e5_;
        if (plastic) { a0 -= epsP[o6]; a1 -= epsP[o6 + 1]; a2 -= epsP[o6 + 2]; a3 -= epsP[o6 + 3]; a4 -= epsP[o6 + 4]; a5 -= epsP[o6 + 5]; }
        if (mat.ortho) {
          const D = mat.D;
          s0 = D[0] * a0 + D[1] * a1 + D[2] * a2 + D[3] * a3 + D[4] * a4 + D[5] * a5;
          s1 = D[6] * a0 + D[7] * a1 + D[8] * a2 + D[9] * a3 + D[10] * a4 + D[11] * a5;
          s2 = D[12] * a0 + D[13] * a1 + D[14] * a2 + D[15] * a3 + D[16] * a4 + D[17] * a5;
          s3 = D[18] * a0 + D[19] * a1 + D[20] * a2 + D[21] * a3 + D[22] * a4 + D[23] * a5;
          s4 = D[24] * a0 + D[25] * a1 + D[26] * a2 + D[27] * a3 + D[28] * a4 + D[29] * a5;
          s5 = D[30] * a0 + D[31] * a1 + D[32] * a2 + D[33] * a3 + D[34] * a4 + D[35] * a5;
        } else {
          const tr = lam * (a0 + a1 + a2);
          s0 = tr + mu2 * a0; s1 = tr + mu2 * a1; s2 = tr + mu2 * a2; s3 = mu * a3; s4 = mu * a4; s5 = mu * a5;
        }
      }
      if (plastic && mat.tab) {
        // 移動硬化需以相對應力（σ − 背應力）判斷，直接進入回歸映射
        const q = Math.sqrt(0.5 * ((s0 - s1) ** 2 + (s1 - s2) ** 2 + (s2 - s0) ** 2) + 3 * (s3 * s3 + s4 * s4 + s5 * s5));
        if (mat.kin || q > syGp[gi] * (mat.rf || 1)) {
          eps[0] = e0_; eps[1] = e1_; eps[2] = e2_; eps[3] = e3_; eps[4] = e4_; eps[5] = e5_;
          for (let k = 0; k < 6; k++) epOld[k] = epsP[o6 + k];
          const an = updateJ2(mat, eps, epOld, alpha[gi], sig, ep6, null);
          alpha[gi] = an;
          for (let k = 0; k < 6; k++) epsP[o6 + k] = ep6[k];
          if (!mat.kin) syGp[gi] = yieldAt(mat.tab, an)[0];
          s0 = sig[0]; s1 = sig[1]; s2 = sig[2]; s3 = sig[3]; s4 = sig[4]; s5 = sig[5];
        }
      }
      // 節點力與顯示用應力
      let c0 = s0, c1 = s1, c2 = s2, c3 = s3, c4 = s4, c5 = s5;
      if (nlgeom) {
        const f00 = 1 + h00, f01 = h01, f02 = h02, f10 = h10, f11 = 1 + h11, f12 = h12, f20 = h20, f21 = h21, f22 = 1 + h22;
        const J = f00 * (f11 * f22 - f12 * f21) - f01 * (f10 * f22 - f12 * f20) + f02 * (f10 * f21 - f11 * f20);
        if (J < minJ) minJ = J;
        // P = F·S（S：s0 s3 s5 / s3 s1 s4 / s5 s4 s2）
        const p00 = f00 * s0 + f01 * s3 + f02 * s5, p01 = f00 * s3 + f01 * s1 + f02 * s4, p02 = f00 * s5 + f01 * s4 + f02 * s2;
        const p10 = f10 * s0 + f11 * s3 + f12 * s5, p11 = f10 * s3 + f11 * s1 + f12 * s4, p12 = f10 * s5 + f11 * s4 + f12 * s2;
        const p20 = f20 * s0 + f21 * s3 + f22 * s5, p21 = f20 * s3 + f21 * s1 + f22 * s4, p22 = f20 * s5 + f21 * s4 + f22 * s2;
        for (let a = 0; a < nen; a++) {
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2], p = 3 * elems[on + a];
          fint[p] += w * (p00 * dx + p01 * dy + p02 * dz);
          fint[p + 1] += w * (p10 * dx + p11 * dy + p12 * dz);
          fint[p + 2] += w * (p20 * dx + p21 * dy + p22 * dz);
        }
        // σ = P·Fᵀ / J
        const iJ = 1 / (Math.abs(J) > 1e-12 ? J : 1e-12);
        c0 = (p00 * f00 + p01 * f01 + p02 * f02) * iJ; c1 = (p10 * f10 + p11 * f11 + p12 * f12) * iJ; c2 = (p20 * f20 + p21 * f21 + p22 * f22) * iJ;
        c3 = (p00 * f10 + p01 * f11 + p02 * f12) * iJ; c4 = (p10 * f20 + p11 * f21 + p12 * f22) * iJ; c5 = (p00 * f20 + p01 * f21 + p02 * f22) * iJ;
      } else {
        for (let a = 0; a < nen; a++) {
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2], p = 3 * elems[on + a];
          fint[p] += w * (dx * s0 + dy * s3 + dz * s5);
          fint[p + 1] += w * (dy * s1 + dx * s3 + dz * s4);
          fint[p + 2] += w * (dz * s2 + dy * s4 + dx * s5);
        }
      }
      sigGp[o6] = c0; sigGp[o6 + 1] = c1; sigGp[o6 + 2] = c2; sigGp[o6 + 3] = c3; sigGp[o6 + 4] = c4; sigGp[o6 + 5] = c5;
      if (trackDmg) {
        let dv;
        if (mat.brittle) { sig[0] = c0; sig[1] = c1; sig[2] = c2; sig[3] = c3; sig[4] = c4; sig[5] = c5; dv = principalMax(sig) / mat.su; }
        else if (plastic && mat.tab) dv = alpha[gi] / mat.ef;
        else dv = Math.sqrt(0.5 * ((c0 - c1) ** 2 + (c1 - c2) ** 2 + (c2 - c0) ** 2) + 3 * (c3 * c3 + c4 * c4 + c5 * c5)) / mat.su;
        if (dv > dmgGp[gi]) dmgGp[gi] = dv;
      }
    }
  }
  return { maxRate, maxRf, minJ };
}
