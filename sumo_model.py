"""Differential-drive model and ring-out rules for MiniSumo."""
import json
import os

import numpy as np

CONFIG_FILE = "config_sumo.json"


class MiniSumoEnv:
    def __init__(self):
        self.nombre_robot   = "Mark11_Hercules"
        self.nombre_rival   = "Rival"
        self.M              = 0.485
        self.m_llanta       = 0.022
        self.r              = 0.0145
        self.L              = 0.054
        self.R, self.Kt, self.Ke = 1.875, 0.119, 0.137
        self.V_nominal      = 9.0
        self.porcentaje_vel = 100.0
        self.rival_es_bot   = True   

        self.radio_dohyo_blanco = 0.36
        self.radio_dohyo_total  = 0.385
        self.dt = 1.0 / 60.0

        self.num_pasos        = 0
        self.traza_posiciones = []
        self.obs              = np.zeros(7, dtype=np.int8)

        self.cargar_configuracion()
        self._recalcular_J()

    def _recalcular_J(self):
        self.J            = 1e-6 + 0.5 * self.m_llanta * self.r**2 + self.M * self.r**2 / 2
        self.num_FT       = self.Kt
        self.den_FT_s     = self.J * self.R
        self.den_FT_const = self.Kt * self.Ke

    def guardar_configuracion(self):
        config = {
            "nombre_robot": self.nombre_robot,
            "nombre_rival": self.nombre_rival,
            "M": self.M, "m_llanta": self.m_llanta,
            "r": self.r, "L": self.L,
            "porcentaje_vel": self.porcentaje_vel,
        }
        try:
            with open(CONFIG_FILE, 'w') as f:
                json.dump(config, f, indent=4)
        except Exception:
            pass

    def cargar_configuracion(self):
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, 'r') as f:
                    c = json.load(f)
                self.nombre_robot   = c.get("nombre_robot",   self.nombre_robot)
                self.nombre_rival   = c.get("nombre_rival",   self.nombre_rival)
                self.M              = c.get("M",              self.M)
                self.m_llanta       = c.get("m_llanta",       self.m_llanta)
                self.r              = c.get("r",              self.r)
                self.L              = c.get("L",              self.L)
                self.porcentaje_vel = c.get("porcentaje_vel", self.porcentaje_vel)
            except Exception:
                pass

    def reset(self, seed=None, options=None):
        d = np.random.uniform(0.25, 0.32)
        a = np.random.uniform(0, 2 * np.pi)
        self.robot_pos   = np.array([d * np.cos(a),          d * np.sin(a)])
        self.rival_pos   = np.array([d * np.cos(a + np.pi),  d * np.sin(a + np.pi)])
        self.robot_theta = np.random.uniform(0, 2 * np.pi)
        self.rival_theta = np.random.uniform(0, 2 * np.pi)
        self.num_pasos   = 0
        self.traza_posiciones = []
        self.omega_izq = self.omega_der = 0.0
        self.obs = np.zeros(7, dtype=np.int8)
        return self.obs, {}

    def step(self, action):
        fv    = np.clip(self.porcentaje_vel / 100.0, 0.0, 1.0)
        v_izq = action[0] * self.V_nominal * fv
        v_der = action[1] * self.V_nominal * fv

        tau   = self.den_FT_s / self.den_FT_const
        alpha = min(1.0, self.dt / tau)
        scale = self.num_FT / self.den_FT_const

        self.omega_izq = (1 - alpha) * self.omega_izq + alpha * v_izq * scale
        self.omega_der = (1 - alpha) * self.omega_der + alpha * v_der * scale

        v_lin = (self.omega_der + self.omega_izq) * self.r / 2.0
        v_ang = (self.omega_der - self.omega_izq) * self.r / self.L

        self.robot_theta += v_ang * self.dt
        self.robot_pos   += v_lin * np.array([np.cos(self.robot_theta),
                                               np.sin(self.robot_theta)]) * self.dt

        vel_rival = 0.35
        if self.rival_es_bot:
            vec  = self.robot_pos - self.rival_pos
            dist = np.linalg.norm(vec)
            if dist > 0:
                d = vec / dist
                self.rival_pos   += d * vel_rival * self.dt
                self.rival_theta  = np.arctan2(d[1], d[0])

        vec_col = self.rival_pos - self.robot_pos
        dist_c  = np.linalg.norm(vec_col)
        if dist_c == 0:
            dist_c = 0.001
        rc = 0.08
        if dist_c < rc:
            ov  = rc - dist_c
            sep = vec_col / dist_c
            self.robot_pos -= sep * (ov / 2)
            self.rival_pos += sep * (ov / 2)
            if v_lin > 0:
                dp = np.array([np.cos(self.robot_theta), np.sin(self.robot_theta)])
                self.rival_pos += dp * v_lin * self.dt * 0.8
                self.robot_pos -= dp * v_lin * self.dt * 0.2
            if self.rival_es_bot:
                db = np.array([np.cos(self.rival_theta), np.sin(self.rival_theta)])
                self.robot_pos += db * vel_rival * self.dt * 0.8
                self.rival_pos -= db * vel_rival * self.dt * 0.2

        if np.isnan(self.robot_pos).any() or np.isnan(self.rival_pos).any():
            self.reset()
            return self.obs, 0, True, False, {}

        self.traza_posiciones.append(tuple(self.robot_pos))
        if len(self.traza_posiciones) > 40:
            self.traza_posiciones.pop(0)

        term_robot = bool(np.linalg.norm(self.robot_pos) > self.radio_dohyo_total)
        term_rival = bool(np.linalg.norm(self.rival_pos) > self.radio_dohyo_total)
        terminated = term_robot or term_rival

        if term_robot:   reward = -100.0
        elif term_rival: reward =  150.0
        else:            reward =   -0.1

        self.obs = np.zeros(7, dtype=np.int8)
        return self.obs, reward, terminated, False, \
               {'out_robot': term_robot, 'out_rival': term_rival}
