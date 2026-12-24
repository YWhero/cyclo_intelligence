"""Task 1059 CATD v2 filter, adapted from Dongkkka/task1059_paperstudy_catd_frontend."""
from hashlib import sha256
from pathlib import Path
from collections import deque
import math
import io

import numpy as np
import torch
from torch import nn

from catd_inputs import BUNDLE_SHA


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float32)

def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float32)

def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)


def compute_sh5_jn_single(q_r: np.ndarray) -> np.ndarray:
    """Single-tick exact analytical SH5 right-hand fingertip normal-force Jacobian j_n(q): (5, 4)."""
    axes, offsets, normals = [], [], []
    # Thumb (finger 0)
    R1 = _rx(float(q_r[0])); p1 = np.zeros(3, dtype=np.float32); z1 = R1[:, 0]
    p2 = p1 + R1 @ np.array([0.039, 0.0, 0.0], dtype=np.float32)
    R2 = R1 @ _rz(float(q_r[1])); z2 = R2[:, 2]
    p3 = p2 + R2 @ np.array([0.0, 0.028, 0.0], dtype=np.float32)
    R3 = R2 @ _rx(float(q_r[2])); z3 = R3[:, 0]
    p4 = p3 + R3 @ np.array([0.0, 0.0355, 0.0], dtype=np.float32)
    R4 = R3 @ _rx(float(q_r[3])); z4 = R4[:, 0]
    ptip = p4 + R4 @ np.array([0.0, 0.025, 0.0], dtype=np.float32); ntip = R4[:, 2]
    axes.extend((z1, z2, z3, z4))
    offsets.extend(ptip - pk for pk in (p1, p2, p3, p4))
    normals.extend([ntip] * 4)

    # The other four fingers share the same URDF chain.
    q = q_r[4:].reshape(4, 4)
    Ra = np.stack([_rx(float(a)) for a in q[:, 0]])
    Rm = Ra @ np.stack([_ry(float(a)) for a in q[:, 1]])
    Rp = Rm @ np.stack([_ry(float(a)) for a in q[:, 2]])
    Rd = Rp @ np.stack([_ry(float(a)) for a in q[:, 3]])
    pm = Ra @ np.array([.0165, 0, .0235], dtype=np.float32)
    link = np.array([0, 0, .0355], dtype=np.float32)
    pp = pm + Rm @ link
    pd = pp + Rp @ link
    tips = pd + Rd @ np.array([0, 0, .025], dtype=np.float32)
    axes.extend(np.stack((Ra[:, :, 0], Rm[:, :, 1], Rp[:, :, 1], Rd[:, :, 1]), axis=1).reshape(-1, 3))
    offsets.extend(np.stack((tips, tips - pm, tips - pp, tips - pd), axis=1).reshape(-1, 3))
    normals.extend(np.repeat(Rd[:, :, 0], 4, axis=0))
    crosses = np.cross(axes, offsets)
    return np.array([np.dot(c, n) for c, n in zip(crosses, normals)], dtype=np.float32).reshape(5, 4)


class FreeSpaceCurrentLSTM(nn.Module):
    def __init__(self, in_dim=60, hidden=128, out_dim=20):
        super().__init__()
        self.core = nn.LSTM(in_dim, hidden, num_layers=2, batch_first=True)
        self.head = nn.Sequential(nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, out_dim))

    def forward(self, x):
        return self.head(self.core(x)[0][:, -1])


class OnlineCATDv2Filter:
    """Task 1059 60D current estimator and 45-taxel drift observer."""

    def __init__(self, artifact_path: str, mode: str = "g2_l2_urdf", hot_start_lptn: bool = False):
        torch.set_num_threads(1)
        self.mode = mode
        self.hot_start_lptn = hot_start_lptn
        data = Path(artifact_path).read_bytes()
        if sha256(data).hexdigest() != BUNDLE_SHA:
            raise ValueError("CATD bundle SHA-256 mismatch")
        art = torch.load(io.BytesIO(data), map_location="cpu", weights_only=False)
        self.net = FreeSpaceCurrentLSTM(60, 128, 20)
        self.net.load_state_dict(art["lstm_state_dict"])
        self.net.eval()
        # Keep the frequently reused recurrent matrices column-contiguous on
        # ARM. TorchScript specializes the fixed 10x60 inference window once.
        for name, parameter in self.net.core.named_parameters():
            if name.startswith('weight_'):
                parameter.data = parameter.data.t().contiguous().t()
        example = torch.zeros(1, int(art['seq_len']), 60)
        self.net = torch.jit.freeze(torch.jit.trace(self.net, example).eval())
        self.xm = art["xm"].astype(np.float32)
        self.xs = art["xs"].astype(np.float32)
        self.ym = art["ym"].astype(np.float32)
        self.ys = art["ys"].astype(np.float32)
        self.tau_l2 = art["tau_l2"].astype(np.float32)
        self.tau_jac = art["tau_jac"].astype(np.float32)
        self.tau_g2 = art["tau_g2"].astype(np.float32)
        self.b_cold = art["b_cold"].astype(np.float32)
        self.lptn_cfg = art.get("lptn_params", None)
        self.seq_len = int(art.get("seq_len", 10))

        self.buf = deque(maxlen=self.seq_len)
        self.b = None
        self.v = np.zeros(45, dtype=np.float64)
        self.gf = np.zeros(5, dtype=np.float32)
        self.I_pred = None
        self.T_m = None
        self.T_tip = None

    def _lptn_step(self, temp_r_20: np.ndarray, eff_r_20: np.ndarray) -> np.ndarray:
        if self.lptn_cfg is None:
            return self.b_cold.copy()
        c = self.lptn_cfg
        tf = temp_r_20.reshape(5, 4).mean(axis=1).astype(np.float64)
        pf = (eff_r_20.reshape(5, 4) ** 2).mean(axis=1).astype(np.float64) / 1e5
        if self.T_m is None:
            self.T_m = tf.copy(); self.T_tip = tf.copy()
        dt = 0.01
        tau_m, tau_tip, tau_amb = c["tau_m"], c["tau_tip"], c["tau_amb"]
        rate = 1.0 / tau_tip + 1.0 / tau_amb
        self.T_m += (1.0 - np.exp(-dt / tau_m)) * (tf - self.T_m) + c["joule_gain"] * pf * dt
        T_eq = (self.T_m / tau_tip + c["T_amb"] / tau_amb) / rate
        self.T_tip += (1.0 - np.exp(-dt * rate)) * (T_eq - self.T_tip)
        lin_45 = np.repeat(self.T_tip - 42.0, 9)
        beta = c["beta"]
        knee_f = np.log1p(np.exp(np.clip(beta * (self.T_tip - c["T_knee"]), -30, 30))) / beta
        knee_45 = np.repeat(knee_f, 9)
        return np.maximum(c["b_floor"] + c["w_lin"] * lin_45 + c["w_knee"] * knee_45, 0.0).astype(np.float32)

    @torch.inference_mode()
    def step(self, q_r: np.ndarray, v_r: np.ndarray, u_r: np.ndarray, eff_r: np.ndarray,
             temp_r: np.ndarray, p_raw: np.ndarray) -> np.ndarray:
        feat = np.concatenate([q_r, v_r, u_r - q_r]).astype(np.float32)
        if len(self.buf) == 0:
            for _ in range(self.seq_len):
                self.buf.append(feat)
        else:
            self.buf.append(feat)

        b_lptn = self._lptn_step(temp_r, eff_r) if temp_r is not None and (self.mode == "lptn" or self.hot_start_lptn) else None
        if self.mode == "lptn":
            self.b = b_lptn.astype(np.float64)
            return np.maximum(p_raw - b_lptn, 0.0).astype(np.float32)

        x = (np.stack(self.buf, axis=0) - self.xm) / self.xs
        pred_eff = self.net(torch.from_numpy(x[None])).numpy()[0] * self.ys + self.ym
        self.I_pred = pred_eff
        resid = eff_r - pred_eff

        if self.mode == "nogate":
            g_f = np.ones(5, dtype=np.float32)
        else:
            jn = compute_sh5_jn_single(q_r) if self.mode == "g2_l2_urdf" else None
            g_f = np.zeros(5, dtype=np.float32)
            for f in range(5):
                rf = resid[4*f : 4*f+4]
                if self.mode == "catd_l2":
                    ratio = float(np.linalg.norm(rf)) / (self.tau_l2[f] + 1e-6)
                else:  # g2_l2_urdf (Stage 2 #1 Unsupervised Winner!)
                    s_l2 = float(np.linalg.norm(rf)) / (self.tau_l2[f] + 1e-5)
                    jf = jn[f]
                    s_jac = abs(float(np.dot(jf, rf))) / (float(np.linalg.norm(jf)) + 1e-4)
                    s_jac_n = s_jac / (self.tau_jac[f] + 1e-5)
                    s_g2 = 0.5 * s_l2 + 0.5 * s_jac_n
                    ratio = s_g2 / (self.tau_g2[f] + 1e-6)
                g_f[f] = 1.0 / (1.0 + math.exp(max(-40.0, min(40.0, 3.0 * (ratio - 1.35)))))

        self.gf = g_f
        if self.b is None:
            if b_lptn is not None and self.hot_start_lptn and float(g_f.mean()) < 0.5:
                self.b = b_lptn.astype(np.float64)
            else:
                self.b = p_raw.astype(np.float64)

        g45 = np.repeat(g_f, 9)
        b_pred = self.b + g45 * self.v
        err = p_raw - b_pred
        self.b = b_pred + (0.08 * g45) * err
        self.v = 0.995 * self.v + (0.002 * g45) * err
        # STRICT 0-ANCHORED PURE CONTACT FORCE OUTPUT!
        return np.maximum(p_raw - self.b, 0.0).astype(np.float32)
