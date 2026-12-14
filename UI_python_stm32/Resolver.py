# resolver.py
from __future__ import annotations
import math
from dataclasses import dataclass
from typing import Dict, Tuple
import numpy as np

# --------------------- cos/sin ---------------------
def get_phase2(angle: float) -> Tuple[float, float]:
    return math.cos(angle), math.sin(angle)

# --------------------- IIR  ----------------------
class IIR:
    def __init__(self, alpha: float = 0.095, beta: float = 0.105, name: str = "iir"):
        self.alpha = float(alpha)
        self.beta  = float(beta)
        self.y     = 0.0
        self.s2    = 0.0
        self.name  = name

    def reset(self):
        self.y = 0.0
        self.s2 = 0.0

    def avg(self, x: float) -> float:
        
        self.y += self.alpha * (x - self.y)
        
        err = x - self.y
        self.s2 += self.beta * (err*err - self.s2)
        return self.y

    def sigma2(self) -> float:
        return self.s2

# --------------------- parameter ----------------------
@dataclass
class ResolverParam:
    r_s: float; l_s: float
    r_m: float; l_m: float
    k: float;   k_i: float
    k_m_c_i: float

# --------------------- angle ----------------------
def _unwrap(prev_cont: float, curr_wrapped: float, period: float) -> float:
    d = curr_wrapped - prev_cont
    d -= round(d / period) * period
    return prev_cont + d

# --------------------- resolver -----------------------
class Resolver:
    def __init__(self,
                 param: ResolverParam,
                 dt: float,
                 alpha_pq: float = 0.095,
                 beta_pq:  float = 0.105,
                 alpha_x:  float = 0.095,
                 beta_x:   float = 0.105):
        self.p = param
        self.dt   = float(dt)
        self.dt_i = 1.0 / self.dt

        # 이전 샘플(전류)
        self.adc_st_old = np.zeros(2, dtype=float)
        self.adc_mv_old = np.zeros(2, dtype=float)

        # p,q : IIR (stator/mover 각각 p,q)
        self.phAVG_s = (IIR(alpha_pq, beta_pq, "ps"), IIR(alpha_pq, beta_pq, "qs"))
        self.phAVG_m = (IIR(alpha_pq, beta_pq, "pm"), IIR(alpha_pq, beta_pq, "qm"))

        # x_hat : IIR
        self.x_s_avg = IIR(alpha_x, beta_x, "xs")
        self.x_m_avg = IIR(alpha_x, beta_x, "xm")
        self.x_dot_avg = IIR(alpha_x, beta_x, "dot")

        # 출력 상태
        self.x_hat_s = 0.0; self.x_hat_s_dot = 0.0
        self.x_hat_m = 0.0; self.x_hat_m_dot = 0.0
        self.x_hat   = 0.0; self.x_hat_dot   = 0.0

        # 언랩 상태
        self._period = 2.0 * math.pi
        self._ang_s_cont = 0.0
        self._ang_m_cont = 0.0
        self._unwrap_init = True

    def reset(self):
        self.adc_st_old[:] = 0.0
        self.adc_mv_old[:] = 0.0
        for f in (*self.phAVG_s, *self.phAVG_m, self.x_s_avg, self.x_m_avg):
            f.reset()
        self.x_hat_s = self.x_hat_s_dot = 0.0
        self.x_hat_m = self.x_hat_m_dot = 0.0
        self.x_hat   = self.x_hat_dot   = 0.0

        self._ang_s_cont = 0.0
        self._ang_m_cont = 0.0
        self._unwrap_init = True

    @staticmethod
    def _q_component(v: np.ndarray, i: np.ndarray) -> float:
        """v·(i⊥) = -v_x*i_y + v_y*i_x"""
        return -v[0] * i[1] + v[1] * i[0]

    def update(self,
               adc_stator: np.ndarray, adc_mover: np.ndarray,
               VS_S: np.ndarray, VS_M: np.ndarray,
               w_m: float) -> Dict[str, float]:
        adc_st = np.asarray(adc_stator, dtype=float).reshape(2,)
        adc_mv = np.asarray(adc_mover,  dtype=float).reshape(2,)
        VS_S   = np.asarray(VS_S,       dtype=float).reshape(2,)
        VS_M   = np.asarray(VS_M,       dtype=float).reshape(2,)

        # ---------- stator  ----------
        V_S_tild = VS_S - self.p.r_s * adc_st - self.p.l_s * (adc_st - self.adc_st_old) * self.dt_i
        p  = float(np.dot(V_S_tild, adc_mv))
        q  = float(self._q_component(V_S_tild, adc_mv))
        ph = self.phAVG_s[0].avg(p)    # IIR
        qh = self.phAVG_s[1].avg(q)    # IIR

        ang_s_wrapped = math.atan2(qh, -ph)          # [-pi, pi]
        if self._unwrap_init:
            self._ang_s_cont = ang_s_wrapped
        else:
            self._ang_s_cont = _unwrap(self._ang_s_cont, ang_s_wrapped, self._period)
        x_s_raw = self._ang_s_cont * self.p.k_i       # x = theta/k (연속각 기반)
        self.x_hat_s = self.x_s_avg.avg(x_s_raw)      # IIR

        k_c, k_s = get_phase2(self.p.k * self.x_hat_s)
        amp2 = float(np.dot(adc_mv, adc_mv))
        den  = max(amp2, 1e-12)  # to prevent zero division error
        self.x_hat_s_dot = w_m * self.p.k_i - (ph * k_s + qh * k_c) * self.p.k_m_c_i / den

        # ---------- mover  ----------
        V_M_tild = VS_M - self.p.r_m * adc_mv - self.p.l_m * (adc_mv - self.adc_mv_old) * self.dt_i
        p2  = float(np.dot(V_M_tild, adc_st))
        q2  = float(self._q_component(V_M_tild, adc_st))
        ph2 = self.phAVG_m[0].avg(p2)  # IIR
        qh2 = self.phAVG_m[1].avg(q2)  # IIR

        ang_m_wrapped = math.atan2(qh2, -ph2)
        if self._unwrap_init:
            self._ang_m_cont = ang_m_wrapped
            self._unwrap_init = False
        else:
            self._ang_m_cont = _unwrap(self._ang_m_cont, ang_m_wrapped, self._period)
        x_m_raw = self._ang_m_cont * self.p.k_i
        self.x_hat_m = self.x_m_avg.avg(x_m_raw)

        k_c, k_s = get_phase2(self.p.k * self.x_hat_m)
        amp2 = float(np.dot(adc_st, adc_st))
        den  = max(amp2, 1e-12)
        self.x_hat_m_dot = w_m * self.p.k_i - (ph2 * k_s + qh2 * k_c) * self.p.k_m_c_i / den

      
        self.x_hat     = 0.5 * (self.x_hat_s - self.x_hat_m)   
        x_hat_dot_raw = (self.x_hat_m_dot - self.x_hat_s_dot)
        self.x_hat_dot = self.x_dot_avg.avg(x_hat_dot_raw)

        
        self.adc_st_old = adc_st
        self.adc_mv_old = adc_mv

        return dict(
            x_hat_s=self.x_hat_s,     x_hat_s_dot=self.x_hat_s_dot,
            x_hat_m=self.x_hat_m,     x_hat_m_dot=self.x_hat_m_dot,
            x_hat=self.x_hat,         x_hat_dot=self.x_hat_dot,
        )
