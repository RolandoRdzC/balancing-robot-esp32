#!/usr/bin/env python3
"""Reproduce la grafica del script de MATLAB (figure(1), 5 subplots) a partir de un datos.txt.

Uso: python3 plot_run.py corridas/174.txt [salida.png]
Mismas transformaciones que el .m: alpha = -datos(2,:), theta = -datos(3,:).
"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

archivo = sys.argv[1] if len(sys.argv) > 1 else "datos.txt"
salida = sys.argv[2] if len(sys.argv) > 2 else archivo.rsplit(".", 1)[0] + "_matlab.png"

d = np.loadtxt(archivo).T          # 9 renglones, como fscanf(fid,'%f',[9 inf])
t = d[0]; alpha = -d[1]; theta = -d[2]; v = d[3]; vd = d[4]
omegal = d[5]; omegar = d[6]; ul = d[7]; ur = d[8]

plt.rcParams.update({"mathtext.fontset": "cm", "font.size": 9})
azul, naranja = "#0072BD", "#D95319"          # colores por defecto de MATLAB
fig, ax = plt.subplots(5, 1, figsize=(11, 6.2), sharex=False)

ax[0].plot(t, vd, color=azul); ax[0].plot(t, v, color=naranja)
ax[0].set_ylim(-0.5, 0.5)
ax[0].legend([r"$v_d[\frac{m}{s}]$", r"$v[\frac{m}{s}]$"], loc="upper right")

ax[1].plot(t, theta, color=azul)
ax[1].legend([r"$\theta[rad]$"], loc="upper right")

ax[2].plot(t, alpha, color=azul)
ax[2].legend([r"$\alpha[rad]$"], loc="upper right")

ax[3].plot(t, omegal, color=azul); ax[3].plot(t, ul, color=naranja)
ax[3].legend([r"$\omega_l[\frac{rad}{s}]$", r"$u_l[V]$"], loc="upper right")

ax[4].plot(t, omegar, color=azul); ax[4].plot(t, ur, color=naranja)
ax[4].legend([r"$\omega_r[\frac{rad}{s}]$", r"$u_r[V]$"], loc="upper right")
ax[4].set_xlabel(r"$t[s]$")

for a in ax:
    a.grid(True, color="#d9d9d9")
    a.set_xlim(t[0], t[-1])
fig.tight_layout()
fig.savefig(salida, dpi=130)
print(salida)
