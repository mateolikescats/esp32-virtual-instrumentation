"""Diagrama de bloques de la solucion, con el estilo del preinforme 1."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle

AZUL = ("#dae8fc", "#6c8ebf"); VERDE = ("#d5e8d4", "#82b366"); ROJO = ("#f8cecc", "#b85450")
LINEA, TXT, GRIS = "#5b6b82", "#16202e", "#4D5156"
fig, ax = plt.subplots(figsize=(10, 7.1)); ax.set_xlim(0, 100); ax.set_ylim(0, 71); ax.axis("off")

def bloque(x, y, w, h, tit, cuerpo, c):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1", fc=c[0], ec=c[1], lw=1.1))
    ax.text(x+w/2, y+h-.9, tit, ha="center", va="top", fontsize=8.2, fontweight="bold", color=TXT)
    ax.text(x+w/2, y+(h-2.6)/2, cuerpo, ha="center", va="center", fontsize=7.3, color=TXT, linespacing=1.2)

def flecha(pts, etq=None, pos=None, bg=True, estilo="-|>"):
    xs, ys = zip(*pts)
    if len(pts) > 2: ax.plot(xs[:-1], ys[:-1], color=LINEA, lw=1.4, solid_capstyle="round", solid_joinstyle="round")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle=estilo, mutation_scale=10, lw=1.4, color=LINEA, shrinkA=0, shrinkB=0))
    if etq:
        ax.text(*pos, etq, ha="center", va="center", fontsize=7, color=TXT, linespacing=1.1,
                bbox=dict(fc="white", ec="none", pad=1.2) if bg else None)

# --- Computador
ax.text(1, 69.8, "Computador (Python)", fontsize=8.2, color=GRIS, fontweight="bold", va="center")
Y0, H0 = 57, 11.5; ym = Y0+H0/2
bloque(1, Y0, 19, H0, "1. Puerto serial USB", "Recibe códigos del ADC y\ncuentas; envía los ciclos\nde trabajo", AZUL)
bloque(27, Y0, 21, H0, "2. Conversión", r"$V_{out}\to T$ (10 mV/°C)"+"\n"+r"cuentas $\to$ RPM"+"\nMedia móvil", AZUL)
bloque(55, Y0, 20, H0, "3. Comparador y PID", r"$e=r-y$; $u\to D$ (%)"+"\nSaturación y anti-windup\n"+r"$T_s$: 1 s (T), 50 ms (RPM)", AZUL)
bloque(81.5, Y0, 17.5, H0, "4. Interfaz gráfica", "Referencias, ganancias\nInicio, parada, emergencia\nGráficas, registro CSV", AZUL)
flecha([(20, ym), (27, ym)], "ADC,\ncuentas", (23.5, ym+2.6), bg=False)
flecha([(48, ym), (55, ym)], r"$T$, RPM", (51.5, ym+1.6), bg=False)
flecha([(81.5, ym+2.2), (75, ym+2.2)], r"$r,K_{p,i,d}$", (78.2, ym+3.8), bg=False)
flecha([(75, ym-2.2), (81.5, ym-2.2)], r"$y,D,e$", (78.2, ym-3.8), bg=False)
flecha([(62, Y0), (62, 54), (15, 54), (15, Y0)], r"$D_T,\ D_M$ (%)", (38, 54))

# --- ESP32
YE, HE = .5, 49.5; XE = 18
bloque(1, YE, XE-1, HE, "5. ESP32", "Solo adquiere y genera\nseñales (lógica de 3.3 V)\n\nLEDC: dos PWM de\n15 Hz y 20 kHz\n\nADC1 de 12 bits a 0 dB,\npromedia las muestras\n\nPCNT: conteo ×4\ndel encoder\n\nWatchdog: sin comandos\nen 0.5 s pone PWM = 0", AZUL)
flecha([(6, Y0), (6, YE+HE)], "USB", (9.2, 53.5), bg=False, estilo="<|-|>")

# --- Lazo de temperatura
W, XS = 20, [27, 53.5, 80]; WF = 19
y1, y2, h = 38, 25.5, 10
ax.text(27, 50, "Lazo de temperatura", fontsize=8.2, fontweight="bold", color=GRIS, va="center")
bloque(XS[0], y1, W, h, "6. Etapa de potencia", r"$R_b$ y TIP120 en corte o"+"\nsaturación; fuente de 8 V", VERDE)
bloque(XS[1], y1, W, h, "7. Resistencia 22 Ω", "3 W: potencia eléctrica en\n"+r"calor, $P_R\propto D$", ROJO)
bloque(XS[2], y1, WF, h, "8. Masa térmica", "Sube T lentamente:\n"+r"$\tau$ de minutos", ROJO)
bloque(XS[2], y2, WF, h, "9. Sensor LM35", "En contacto con la\nresistencia, a 5 V", ROJO)
bloque(XS[1], y2, W, h, "10. Filtro RC", r"$R_f$ = 2.2 kΩ, $C$ = 100 nF"+"\n"+r"$V_{out}$ de 300 a 350 mV", VERDE)
flecha([(XE, y1+5), (XS[0], y1+5)], "PWM 15 Hz\nGPIO25", (22.5, y1+7.4), bg=False)
flecha([(XS[0]+W, y1+5), (XS[1], y1+5)], r"$I_R$", (XS[0]+W+3.2, y1+6.6), bg=False)
flecha([(XS[1]+W, y1+5), (XS[2], y1+5)], "Calor", (XS[1]+W+3.2, y1+6.6), bg=False)
flecha([(XS[2]+WF/2, y1), (XS[2]+WF/2, y2+h)], "T", (XS[2]+WF/2+1.2, y1-1.2), bg=False)
flecha([(XS[2], y2+5), (XS[1]+W, y2+5)], "10 mV/°C", (XS[1]+W+3.2, y2+6.6), bg=False)
flecha([(XS[1], y2+5), (XE, y2+5)], r"$V_{out}$ (GPIO34)", (35.5, y2+5))

# --- Lazo de velocidad
y3, y4 = 11, .5
ax.text(27, 23, "Lazo de velocidad", fontsize=8.2, fontweight="bold", color=GRIS, va="center")
bloque(XS[0], y3, W, h, "11. Driver DRV8833", "Puente H: IN1 = PWM, IN2 = 0\n"+r"Fuente de 3 V (mín. 2.7 V)", VERDE)
bloque(XS[1], y3, W, h, "12. Motor N20 de 3 V", "Par por fuerza de Lorentz;\n7500 RPM en vacío", ROJO)
bloque(XS[2], y3, WF, h, "13. Caja reductora", "Relación 10:1; 750 RPM\nen el eje de salida", ROJO)
bloque(XS[1], y4, W, 8.5, "14. Encoder Hall", "7 pulsos por vuelta del\nmotor; a 3.3 V", ROJO)
flecha([(XE, y3+5), (XS[0], y3+5)], "PWM 20 kHz\nGPIO26", (22.5, y3+7.4), bg=False)
flecha([(XS[0]+W, y3+5), (XS[1], y3+5)], r"$V_M$", (XS[0]+W+3.2, y3+6.6), bg=False)
flecha([(XS[1]+W, y3+5), (XS[2], y3+5)], r"$\omega_m$", (XS[1]+W+3.2, y3+6.6), bg=False)
flecha([(XS[1]+W/2, y3), (XS[1]+W/2, y4+8.5)], r"$\omega_m$", (XS[1]+W/2+1.6, y3-1), bg=False)
flecha([(XS[1], y4+4.2), (XE, y4+4.2)], "Canales A, B (GPIO18, 19)", (35.5, y4+4.2))

# --- Leyenda
lx, ly = 80, .5
ax.add_patch(Rectangle((lx, ly), 19, 8.5, fc="white", ec="#333333", lw=.7))
for k, (c, t) in enumerate(((AZUL, "Dominio digital"), (VERDE, "Electrónica analógica"), (ROJO, "Térmico o mecánico"))):
    yy = ly+6.9-k*2.65
    ax.add_patch(FancyBboxPatch((lx+.9, yy-.6), 1.8, 1.2, boxstyle="round,pad=0,rounding_size=.3", fc=c[0], ec=c[1], lw=.9))
    ax.text(lx+3.3, yy, t, fontsize=6.3, va="center", color=TXT)
fig.savefig("../figuras/diagrama_bloques.png", dpi=220, bbox_inches="tight", pad_inches=.03)
