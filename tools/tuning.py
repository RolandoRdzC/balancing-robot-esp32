#!/usr/bin/env python3
"""Cliente Bluetooth del balancin (reemplaza al programa de Dev-C++ mientras se sintoniza).

Teclas:  a (1a vez) = ARMAR: motores apagados, muestra la inclinacion en vivo para que lo
                     acomodes en su punto de equilibrio
         a (2a vez) = START real (lee ganancias.json en ese momento)
         s = STOP   q = salir
         c = CALIBRAR: sosten el robot en su punto de equilibrio y presiona c (motores apagados,
             2 s); guarda calpha en ganancias.json
         m = PRUEBA DE MOTORES: sosten el robot con las ruedas AL AIRE y presiona m. Da escalones de
             voltaje (~16 s) y se detiene solo. (amplitud: amp_motores en ganancias.json)
         p = PRUEBA DE PULSOS: la siguiente corrida (a, a) es en su lugar (Vd = 0, sin perfil) y el
             robot recibe empujoncitos de amp_pulsos volts; deten con s despues de ~30 s.

Cada corrida (de 'a' a 's', o hasta que se corte) se guarda en corridas/NNN.txt con las
mismas 9 columnas que datos.txt (t, alpha, theta, v, vd, omegaL, omegaR, uL, uR), y sus
ganancias en corridas/NNN.json. La ultima tambien se copia a datos.txt.
"""
import json, math, os, select, shutil, socket, struct, sys, termios, threading, time, tty

MAC = "70:4b:ca:27:2e:72"   # Bluetooth de la ESP32 (nombre BALANCIN)
CANAL = 1
AQUI = os.path.dirname(os.path.abspath(__file__))
GAN = os.path.join(AQUI, sys.argv[1] if len(sys.argv) > 1 else "ganancias.json")   # p. ej. ganancias_EMBEBIDO.json
CORR = os.path.join(AQUI, "corridas")
ORDEN = ["k1", "k2", "k3", "k4", "kp", "kv", "Ts1", "Vd"]
EXTRA = {"c1": 0.999, "calpha": 0.0, "int_frac": 1.0, "dU_max": 6.0, "t_rampa": 0.0, "init_acc": 0, "vtil_max": 0.0, "int_fuga": 0.0, "dU_min": 0.0, "umbral_dmin": 0.05,
         "usar_gyro": 0, "fv": 1.0, "ajuste_der": 0.0, "comp_fem_dir": 0.0}
TRAMA = 40   # 10 floats por ciclo
calib = {"activa": False, "vals": []}

estado = {"sock": None, "armado": False, "corriendo": False, "f": None, "num": None, "n": 0, "ultimo": None, "salir": False}
lock = threading.Lock()


def p(msg):
    sys.stdout.write("\r" + msg + "\033[K\r\n")
    sys.stdout.flush()


def conectar():
    while not estado["salir"]:
        try:
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            s.connect((MAC, CANAL))
            p("Conectado a BALANCIN por Bluetooth.  [a] start  [s] stop  [q] salir")
            return s
        except OSError as e:
            p(f"No conecta ({e}). Reintento en 2 s... (¿robot encendido?)")
            time.sleep(2)


def siguiente_num():
    os.makedirs(CORR, exist_ok=True)
    nums = [int(f[:3]) for f in os.listdir(CORR) if f[:3].isdigit() and f.endswith(".txt")]
    return max(nums, default=0) + 1


def cerrar_corrida(motivo):
    ilc = estado.get("ilc")
    if ilc is not None and ilc.on and estado.get("cayo"):
        ilc.aprender(completa=False)          # se cayo: aprende solo a bajar velocidad donde hubo apuros
    estado["ilc"] = None
    with lock:
        if estado["f"] is None:
            return
        estado["f"].close()
        estado["fx"].close()
        num, n = estado["num"], estado["n"]
        txt = os.path.join(CORR, f"{num:03d}.txt")
        meta_p = os.path.join(CORR, f"{num:03d}.json")
        meta = json.load(open(meta_p))
        meta.update({"fin": time.strftime("%H:%M:%S"), "muestras": n, "duracion_s": round(n * 0.01, 2), "motivo_fin": motivo,
                     "eventos_perfil": estado.get("eventos", [])})
        json.dump(meta, open(meta_p, "w"), indent=2, ensure_ascii=False)
        shutil.copy(txt, os.path.join(AQUI, "datos.txt"))
        estado.update(f=None, corriendo=False)
    p(f"Corrida {num:03d} guardada ({n*0.01:.2f} s, {motivo}).")


def armar():
    try:
        g = json.load(open(GAN))
    except Exception as e:
        p(f"No pude leer ganancias.json: {e}")
        return
    enviar_config(g)
    estado["sock"].send(bytes([0xAA]) + struct.pack("<8f", 0, 0, 0, 0, 0, 0, 0.01, 0))
    estado["armado"] = True
    p(f"ARMADO (motores apagados). Acomodalo hasta que diga LISTO y presiona a otra vez. Objetivo alpha = {g.get('alpha_arranque', -0.07):+.2f}")


def start():
    try:
        g = json.load(open(GAN))
    except Exception as e:
        p(f"No pude leer ganancias.json: {e}")
        return
    if not estado["armado"]:
        enviar_config(g)
    estado["armado"] = False
    prueba = estado.pop("prueba", None)
    if prueba:
        g = dict(g)
        g.update(perfil_rampa=0, ilc=0, ff_pendiente=0)
        if prueba == "pulsos":
            g["Vd"] = 0.0
            g["nota"] = f"PRUEBA DE PULSOS ({g.get('amp_pulsos', 2.0)} V, en su lugar). " + g.get("nota", "")
        else:
            for k in ORDEN[:6]:
                g[k] = 0.0
            g["Vd"] = 0.0
            g["nota"] = f"PRUEBA DE MOTORES ({g.get('amp_motores', 10.0)} V, ruedas al aire)"
    estado["alpha_obj"] = g.get("alpha_arranque", -0.07)
    if estado["corriendo"]:
        cerrar_corrida("nuevo start")
    num = siguiente_num()
    meta = {"corrida": num, "inicio": time.strftime("%Y-%m-%d %H:%M:%S"), "ganancias": {k: g[k] for k in ORDEN}, "nota": g.get("nota", "")}
    json.dump(meta, open(os.path.join(CORR, f"{num:03d}.json"), "w"), indent=2, ensure_ascii=False)
    with lock:
        estado.update(f=open(os.path.join(CORR, f"{num:03d}.txt"), "w"), fx=open(os.path.join(CORR, f"{num:03d}_extra.txt"), "w"),
                      num=num, n=0, corriendo=True)
    perfil = bool(g.get("perfil_rampa", 0))
    vals = [float(g[k]) for k in ORDEN]
    if perfil:
        vals[7] = 0.0                     # la velocidad la va subiendo el perfil
    estado.update(g=g, eventos=[], perfil=perfil, alpha_f=None, dist=0.0, ilc=ILC(g), cayo=False)
    if prueba == "pulsos":
        estado["sock"].send(bytes([0xAE]) + struct.pack("<2f", 2.0, float(g.get("amp_pulsos", 2.0))))
    elif prueba == "motores":
        estado["sock"].send(bytes([0xAE]) + struct.pack("<2f", 1.0, float(g.get("amp_motores", 10.0))))
    if prueba:
        meta["prueba"] = prueba
        meta["nota"] = g["nota"]
        json.dump(meta, open(os.path.join(CORR, f"{num:03d}.json"), "w"), indent=2, ensure_ascii=False)
        time.sleep(0.05)
    estado["sock"].send(bytes([0xAA]) + struct.pack("<8f", *vals))
    if perfil:
        threading.Thread(target=hilo_perfil, args=(g, num), daemon=True).start()
    p(f"START corrida {num:03d}: " + "  ".join(f"{k}={g[k]}" for k in ORDEN) + ("   [perfil de rampa ACTIVO]" if perfil else ""))
    p("        config: " + "  ".join(f"{k}={g.get(k, v)}" for k, v in EXTRA.items()))


def enviar_config(g):
    cfg = dict(g)
    if g.get("perfil_rampa", 0):
        cfg["t_rampa"] = 0.0          # la rampa de arranque la hace la PC (perfil de velocidad)
    vals = [float(cfg.get(k, v)) for k, v in EXTRA.items()]
    estado["sock"].send(bytes([0xAC]) + struct.pack("<14f", *vals))
    time.sleep(0.05)


def prueba_motores():
    if estado["corriendo"] or estado["armado"]:
        p("Primero deten la corrida (s).")
        return
    p("PRUEBA DE MOTORES: sosten el robot con las RUEDAS AL AIRE (que no toquen nada). Empieza en 2 s...")
    time.sleep(2)
    estado["prueba"] = "motores"
    start()
    def auto_stop(num):
        time.sleep(16.5)
        if estado["corriendo"] and estado["num"] == num:
            stop("fin de prueba de motores")
    threading.Thread(target=auto_stop, args=(estado["num"],), daemon=True).start()


def calibrar():
    if estado["corriendo"]:
        p("Primero deten la corrida (s).")
        return
    g = json.load(open(GAN))
    cfg = dict(g); cfg["init_acc"] = 1; cfg["calpha"] = 0.0
    enviar_config(cfg)
    calib.update(activa=True, vals=[])
    p("Calibrando: manten el robot QUIETO en su punto de equilibrio 2 s (motores apagados)...")
    estado["sock"].send(bytes([0xAA]) + struct.pack("<8f", 0, 0, 0, 0, 0, 0, 0.01, 0))
    time.sleep(2.2)
    estado["sock"].send(bytes([0xAB]))
    calib["activa"] = False
    v = calib["vals"][20:]
    if len(v) < 50:
        p(f"Calibracion fallida: pocas muestras ({len(v)}).")
        return
    media = sum(v) / len(v)
    dev = (sum((x - media) ** 2 for x in v) / len(v)) ** 0.5
    g["calpha"] = round(media, 4)
    json.dump(g, open(GAN, "w"), indent=2, ensure_ascii=False)
    with open(os.path.join(AQUI, "calibraciones.txt"), "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')}\tcalpha={media:.4f}\tdesv={dev:.4f}\tn={len(v)}\n")
    p(f"calpha = {media:+.4f} rad (desv {dev:.4f}{', se movio mucho, repite' if dev > 0.02 else ''}). Guardado en ganancias.json.")


class ILC:
    """Aprendizaje por vuelta (control por aprendizaje iterativo sobre el perfil de velocidad).

    La posicion dentro de la vuelta se mide con los encoders desde cada deteccion de subida
    (la rampa es el marcador de vuelta). Por cada tramo de ilc_bin metros se anota si hubo
    apuros (saturacion de motores, linea perdida, inclinacion excesiva). Al cerrar la vuelta:
      - donde hubo apuros, la velocidad baja ilc_paso_baja (y tambien ilc_anticipa metros antes)
      - donde todo fue bien (ese tramo y los siguientes ilc_anticipa m), sube ilc_paso_sube
    El mapa se guarda en mapa_ilc.json y se sigue mejorando entre corridas.
    """
    ARCHIVO = os.path.join(AQUI, "mapa_ilc.json")

    def __init__(self, g):
        self.on = bool(g.get("ilc", 0))
        self.Vd = float(g["Vd"])
        self.bin = float(g.get("ilc_bin", 0.10))
        self.nb = int(math.ceil(float(g.get("ilc_largo", 4.3)) / self.bin))
        self.vmax = float(g.get("ilc_vmax", 0.24)); self.vmin = float(g.get("ilc_vmin", 0.12))
        self.p_baja = float(g.get("ilc_paso_baja", 0.02)); self.p_sube = float(g.get("ilc_paso_sube", 0.01))
        self.ant = max(1, int(round(float(g.get("ilc_anticipa", 0.4)) / self.bin)))
        self.mapa = None; self.vueltas = 0; self.historia = []
        if self.on and not g.get("ilc_reset", 0) and os.path.exists(self.ARCHIVO):
            try:
                d = json.load(open(self.ARCHIVO))
                if len(d["mapa"]) == self.nb:
                    self.mapa = d["mapa"]; self.vueltas = d.get("vueltas", 0); self.historia = d.get("historia", [])
            except Exception:
                pass
        self.inicio = None
        self.hist_th = []
        self._limpia()

    def _limpia(self):
        z = lambda: [0] * self.nb
        self.n, self.sat, self.lin, self.inc, self.vds = z(), z(), z(), z(), [0.0] * self.nb

    def _b(self, dist):
        return min(self.nb - 1, max(0, int((dist - self.inicio) / self.bin)))

    def frame(self, dist, vd, th, al, ul, ur):
        if not self.on or self.inicio is None:
            return
        b = self._b(dist)
        self.n[b] += 1; self.vds[b] += vd
        self.sat[b] += (abs(ul) >= 10.99 or abs(ur) >= 10.99)
        # linea perdida = el sensor se queda fijo en un valor intermedio (ve puro fondo) ~0.4 s
        self.hist_th.append(th); self.hist_th = self.hist_th[-40:]
        h = self.hist_th
        self.lin[b] += (len(h) == 40 and max(h) - min(h) < 0.015 and 0.03 < abs(sum(h) / 40) < 0.29)
        self.inc[b] += (abs(al) >= 0.5)

    def nueva_vuelta(self, dist):
        if not self.on:
            return
        if self.inicio is not None:
            self.aprender(completa=True)
        self.inicio = dist
        self._limpia()

    def apuro(self, b):
        n = self.n[b]
        return n > 0 and (self.sat[b] / n > 0.25 or self.lin[b] > 0 or self.inc[b] > 0)

    def aprender(self, completa):
        if not self.on or self.inicio is None or sum(self.n) < 50:
            return
        if self.mapa is None:                       # primera vuelta: copia lo que hizo el perfil por sensores
            m = [self.vds[b] / self.n[b] if self.n[b] else None for b in range(self.nb)]
            for b in range(self.nb):
                if m[b] is None:
                    m[b] = next((m[(b - k) % self.nb] for k in range(1, self.nb) if m[(b - k) % self.nb] is not None), self.Vd)
            nuevo = m
            cambios = "mapa inicial"
        else:
            nuevo = list(self.mapa)
            malos = [b for b in range(self.nb) if self.apuro(b)]
            for b in malos:
                for k in range(b - self.ant, b + 1):
                    j = k % self.nb
                    nuevo[j] = min(nuevo[j], self.mapa[j] - self.p_baja)
            if completa:
                for b in range(self.nb):
                    vent = [(b + k) % self.nb for k in range(self.ant + 1)]
                    if self.n[b] and not any(self.apuro(j) for j in vent) and not any(b in range(m - self.ant, m + 1) for m in malos):
                        nuevo[b] = self.mapa[b] + self.p_sube
            cambios = f"{len(malos)} tramos con apuros"
        self.mapa = [round(min(self.vmax, max(self.vmin, x)), 4) for x in nuevo]
        self.vueltas += 1
        prom = self.Vd if not self.mapa else sum(self.mapa) / len(self.mapa)
        self.historia.append({"vuelta": self.vueltas, "hora": time.strftime("%H:%M:%S"), "completa": completa,
                              "cambios": cambios, "vd_promedio_mapa": round(prom, 4)})
        json.dump({"bin_m": self.bin, "vueltas": self.vueltas, "mapa": self.mapa, "historia": self.historia},
                  open(self.ARCHIVO, "w"), indent=1)
        p(f"  >> ILC vuelta {self.vueltas}: {cambios}; Vd promedio del mapa = {prom:.3f}")

    def vd(self, dist):
        if not self.on or self.mapa is None or self.inicio is None:
            return None
        return self.mapa[self._b(dist)]


def hilo_perfil(g, num):
    """Perfil de velocidad: arranque, rampa, bajada (por sensores), aprendizaje por vuelta (ILC),
    ganancias por tramo y precarga de integral (compensacion de pendiente)."""
    Vd = float(g["Vd"]); vd_r = float(g.get("vd_rampa", 0.10))
    t_arr = max(float(g.get("t_rampa", 3.0)), 0.01)
    th_in = float(g.get("umbral_subida", -0.26)); th_out = float(g.get("umbral_salida", -0.20))
    n_in = int(float(g.get("t_detecta", 0.25)) / 0.02); n_out = int(float(g.get("t_salida", 0.5)) / 0.02)
    baja = float(g.get("acel_baja", 0.4)); sube = float(g.get("acel_sube", 0.14))
    base = {k: float(g[k]) for k in ORDEN}
    vd_b = float(g.get("vd_bajada", Vd)); d_b = float(g.get("d_bajada", 1.05)); d_b_max = float(g.get("d_bajada_max", 2.2))
    th_bajo = float(g.get("umbral_bajada", 0.08))
    d_post = float(g.get("d_post_bajada", 0.0))
    # Ganancias por tramo (gain scheduling): diccionarios con las ganancias que cambian
    gan_tramo = {"subida": g.get("gan_subida") or {}, "bajada": g.get("gan_bajada") or {}}
    # Compensacion de pendiente: precarga de la integral al detectar la subida / la cresta
    ff = bool(g.get("ff_pendiente", 0))
    int_sub = g.get("int_subida"); int_cre = g.get("int_cresta"); salto_cre = float(g.get("salto_cresta", 0.06))
    # Cresta anticipada por DISTANCIA: el despegue ocurre siempre a 0.305-0.327 m de detectar la subida
    # (21 subidas). Desde d_cresta y durante d_cresta_len metros la integral pasa de su valor de rampa
    # a int_cresta_obj, para que no tenga que "desenrollarse" con el arranco de velocidad.
    ffc = bool(g.get("ff_cresta", 0)); d_cre = float(g.get("d_cresta", 0.28))
    d_cre_len = max(float(g.get("d_cresta_len", 0.08)), 0.01); int_cre_obj = float(g.get("int_cresta_obj", -0.10))
    d_sub = None; cre_estado = 0; I0 = 0.0
    # Bajada anticipada por DISTANCIA desde la cresta (141: arranque de bajada a 1.71-1.74 m, pico ~1.9 m,
    # rebote del fondo a 2.01-2.05 m). Tramos: (inicio, largo, objetivo de la integral), medidos desde CRESTA_FF.
    ffb = bool(g.get("ff_bajada", 0))
    tramos_b = [(float(g.get("d_bajada_ff", 1.68)), float(g.get("d_bajada_len", 0.08)), float(g.get("int_bajada_obj", 0.03)), None),
                (float(g.get("d_fondo_ff", 1.95)), float(g.get("d_fondo_len", 0.07)), float(g.get("int_fondo_obj", -0.10)), None)]
    # Pie de la rampa siguiente (150-152: el frenon empieza a 1.863-1.883 m del FONDO_FF, 0.48 s antes de detectar la subida)
    if g.get("ff_pie_rampa", 0):
        tramos_b.append((float(g.get("d_fondo_ff", 1.95)) + float(g.get("d_pie_ff", 1.85)), float(g.get("d_pie_len", 0.08)),
                         float(g.get("int_pie_obj", -0.28)), float(g.get("t_pie", 0.2))))
    d_cf = None; tb_i = 0; tb_I0 = None; t_cre = t_tb = 0.0
    d_fondo = None; cre_ini = 0.0; guarda_pie = 0.0; d_fc = float(g.get("d_fondo_cresta", 2.12))
    T_MAX = float(g.get("ff_t_max", 0.6))   # s: tiempo maximo de cada ajuste de la integral
    ilc = estado["ilc"]
    t0 = time.time(); vd_cmd = 0.0; enviado = None; modo = "arranque"; c = 0; d0 = 0.0; d1 = 0.0
    af_min = 0.0; cresta_ff = False

    def precarga(valor, nombre):
        try:
            estado["sock"].send(bytes([0xAD]) + struct.pack("<f", float(valor)))
            estado["eventos"].append([nombre, round(estado["n"] * 0.01, 2)])
        except OSError:
            pass

    while estado.get("corriendo") and estado.get("num") == num and not estado["salir"]:
        t = time.time() - t0
        af = estado.get("alpha_f"); dist = estado.get("dist", 0.0)
        if modo == "arranque":
            objetivo = min(Vd, Vd * t / t_arr)
            vd_cmd = objetivo
            if t >= t_arr:
                modo = "plano"
        else:
            if modo in ("plano", "post_bajada"):
                c = c + 1 if (af is not None and af < th_in) else 0
                if c >= n_in:
                    modo = "subida"; c = 0; af_min = af; cresta_ff = False
                    estado["eventos"].append(["SUBIDA", round(estado["n"] * 0.01, 2)])
                    ilc.nueva_vuelta(dist)
                    d_sub = dist; cre_estado = 0
                    p(f"  >> subida detectada (t={estado['n']*0.01:.2f}s)")
                    if ff and int_sub is not None:
                        precarga(int_sub, "PRECARGA_SUBIDA")
            if modo == "post_bajada" and dist - d1 >= d_post:
                modo = "plano"
                estado["eventos"].append(["VD_NORMAL", round(estado["n"] * 0.01, 2)])
            elif modo == "subida":
                af_min = min(af_min, af) if af is not None else af_min
                if ff and int_cre is not None and not cresta_ff and af is not None and af > af_min + salto_cre:
                    cresta_ff = True
                    precarga(int_cre, "PRECARGA_CRESTA")
                c = c + 1 if (af is not None and af > th_out) else 0
                if c >= n_out:
                    modo = "post_cresta"; c = 0; d0 = dist
                    estado["eventos"].append(["PLANO", round(estado["n"] * 0.01, 2)])
                    p(f"  >> fin de rampa (t={estado['n']*0.01:.2f}s)")
            elif modo == "post_cresta":
                # desde la 2a vuelta el frenado previo a la bajada se mide desde el FONDO_FF anterior (posicion real)
                if d_fondo is not None and 1.0 < dist - d_fondo < 4.5 and g.get("d_pre_fondo"):
                    ir_pre = dist - d_fondo >= float(g["d_pre_fondo"])
                else:
                    ir_pre = dist - d0 >= d_b
                if ir_pre and vd_b < Vd:
                    modo = "pre_bajada"
                    estado["eventos"].append(["PRE_BAJADA", round(estado["n"] * 0.01, 2)])
            elif modo == "pre_bajada":
                if af is not None and af > th_bajo:
                    modo = "bajada"; c = 0
                    estado["eventos"].append(["BAJADA", round(estado["n"] * 0.01, 2)])
                elif dist - d0 >= d_b_max:
                    modo = "plano"
                    estado["eventos"].append(["SIN_BAJADA", round(estado["n"] * 0.01, 2)])
            elif modo == "bajada":
                c = c + 1 if (af is not None and af < 0.0) else 0
                if c >= n_out:
                    modo = "post_bajada"; c = 0; d1 = dist
                    estado["eventos"].append(["FIN_BAJADA", round(estado["n"] * 0.01, 2)])
            # Referencia de la cresta: desde la 2a vuelta se mide desde el FONDO_FF anterior (posicion real, estable
            # con y sin ajuste en el pie de rampa); la deteccion por inclinacion brinca 1.81-1.90 m.
            if g.get("cresta_desde_fondo", 1) and d_fondo is not None and 1.0 < dist - d_fondo < 3.0:
                listo_cre = dist - d_fondo >= d_fc
            else:
                listo_cre = d_sub is not None and dist - d_sub >= d_cre
            if ffc and d_sub is not None and cre_estado < 2 and (cre_estado == 1 or listo_cre):
                if cre_estado == 0:
                    I0 = float(estado.get("iu", 0.0)); cre_estado = 1; t_cre = time.time(); cre_ini = dist
                    d_cf = dist; tb_i = 0; tb_I0 = None
                    estado["eventos"].append(["CRESTA_FF", round(estado["n"] * 0.01, 2)])
                    if I0 >= int_cre_obj:           # la integral ya esta en su valor de plano: nada que hacer
                        cre_estado = 2; d_sub = None
                if cre_estado == 1:
                    # nunca "detener" la integral: termina por distancia o a los T_MAX s, y se suelta si el robot se para
                    frac = min(1.0, max((dist - cre_ini) / d_cre_len, (time.time() - t_cre) / T_MAX))
                    if abs(estado.get("v_f", 1.0)) < 0.03 and time.time() - t_cre > 0.15:
                        # se quedo sin fuerza todavia en la rampa: regresarle el empuje de rampa y cancelar el ajuste
                        frac = 0.0; estado["eventos"].append(["CRESTA_FF_CANCELA", round(estado["n"] * 0.01, 2)])
                        try:
                            estado["sock"].send(bytes([0xAD]) + struct.pack("<f", I0))
                        except OSError:
                            pass
                        cre_estado = 2; d_sub = None
                    if cre_estado == 1:
                        try:
                            estado["sock"].send(bytes([0xAD]) + struct.pack("<f", I0 + frac * (int_cre_obj - I0)))
                        except OSError:
                            pass
                    if frac >= 1.0:
                        cre_estado = 2; d_sub = None
            if ffb and d_cf is not None and tb_i < len(tramos_b):
                d_ini, d_len, obj, t_max = tramos_b[tb_i]
                t_max = t_max or T_MAX
                x = dist - d_cf
                if x > d_ini + d_len + 0.5:          # algo raro (p. ej. deteccion falsa): no tocar nada
                    d_cf = None
                elif x >= d_ini:
                    if tb_I0 is None:
                        tb_I0 = float(estado.get("iu", 0.0)); t_tb = time.time()
                        estado["eventos"].append([("BAJADA_FF", "FONDO_FF", "PIE_FF")[tb_i], round(estado["n"] * 0.01, 2)])
                        if tb_i == 1:
                            d_fondo = dist            # referencia fisica para la cresta de la vuelta siguiente
                    frac = min(1.0, max((x - d_ini) / max(d_len, 0.01), (time.time() - t_tb) / t_max))
                    if tb_i == 0 and abs(estado.get("v_f", 1.0)) < 0.03 and time.time() - t_tb > 0.15:   # (en el pie de rampa v pasa por 0 a proposito)
                        frac = 1.0; estado["eventos"].append(["FF_SUELTA", round(estado["n"] * 0.01, 2)])
                    soltar = frac >= 1.0 and tb_i == 0 and estado["eventos"][-1][0] == "FF_SUELTA"
                    if not soltar:                   # si se solto por estar parado, no se manda el freno
                        try:
                            estado["sock"].send(bytes([0xAD]) + struct.pack("<f", tb_I0 + frac * (obj - tb_I0)))
                        except OSError:
                            pass
                    if frac >= 1.0:
                        if tb_i == 2:                    # termino el ajuste del pie: vigilar la entrada a la rampa
                            guarda_pie = time.time() + float(g.get("t_guarda_pie", 1.0))
                        tb_i += 1; tb_I0 = None
            # Seguro de rampa (173 se fue de frente): si tras el ajuste del pie los dos motores quedan al tope
            # y el robot pasa de 0.30 m/s, se le quita parte del empuje de golpe.
            if guarda_pie and time.time() < guarda_pie:
                if estado.get("n_sat", 0) >= int(g.get("n_sat_pie", 5)) and estado.get("v_f", 0.0) > float(g.get("v_guarda_pie", 0.30)):
                    try:
                        estado["sock"].send(bytes([0xAD]) + struct.pack("<f", max(float(estado.get("iu", 0.0)), float(g.get("int_guarda_pie", -0.18)))))
                    except OSError:
                        pass
                    estado["eventos"].append(["PIE_SEGURO", round(estado["n"] * 0.01, 2)]); guarda_pie = 0.0
            elif guarda_pie:
                guarda_pie = 0.0
            regla = vd_r if modo == "subida" else (vd_b if modo in ("pre_bajada", "bajada", "post_bajada") else Vd)
            v_ilc = ilc.vd(dist)
            if v_ilc is None:
                objetivo = regla
            elif modo in ("subida", "pre_bajada", "bajada") or (modo == "post_cresta" and not g.get("ilc_post_cresta", 0)):
                objetivo = min(v_ilc, regla)   # en rampa, cresta y bajada el ILC solo puede BAJAR la velocidad (135 se cayo con 0.19 en la rampa)
            else:
                objetivo = v_ilc
            if vd_cmd > objetivo:
                vd_cmd = max(objetivo, vd_cmd - baja * 0.02)
            else:
                vd_cmd = min(objetivo, vd_cmd + sube * 0.02)
        estado["vd_cmd"] = vd_cmd
        tramo = "subida" if modo == "subida" else ("bajada" if modo in ("pre_bajada", "bajada") else "plano")
        gan = dict(base); gan.update({k: float(v) for k, v in gan_tramo.get(tramo, {}).items()})
        gan["Vd"] = vd_cmd
        firma = tuple(round(gan[k], 4) for k in ORDEN)
        if enviado is None or firma != enviado:
            try:
                estado["sock"].send(bytes([0xAA]) + struct.pack("<8f", *[gan[k] for k in ORDEN]))
            except OSError:
                return
            enviado = firma
        time.sleep(0.02)


def stop(motivo="tecla s"):
    try:
        estado["sock"].send(bytes([0xAB]))
    except OSError:
        pass
    estado["armado"] = False
    p("STOP enviado.")
    cerrar_corrida(motivo)


_obj_cache = {"t": 0, "v": -0.07}


def json_alpha_obj():
    if time.time() - _obj_cache["t"] > 1:
        try:
            _obj_cache["v"] = float(json.load(open(GAN)).get("alpha_arranque", -0.07))
        except Exception:
            pass
        _obj_cache["t"] = time.time()
    return _obj_cache["v"]


def lector():
    buf = b""
    ult_print = 0
    while not estado["salir"]:
        try:
            r, _, _ = select.select([estado["sock"]], [], [], 0.2)
            if not r:
                continue
            d = estado["sock"].recv(1024)
            if not d:
                raise OSError("conexion cerrada")
        except OSError as e:
            if estado["salir"]:
                return
            p(f"Se perdio la conexion ({e}). El robot se detiene solo.")
            cerrar_corrida("conexion perdida")
            estado["sock"] = conectar()
            buf = b""
            continue
        buf += d
        while len(buf) >= TRAMA:
            vd, v, th, al, wl, ul, wr, ur, acc, iu = struct.unpack("<10f", buf[:TRAMA])
            buf = buf[TRAMA:]
            if calib["activa"]:
                calib["vals"].append(acc)
                continue
            if estado["armado"]:
                if time.time() - ult_print > 0.15:
                    ult_print = time.time()
                    obj = json_alpha_obj()
                    err = al - obj
                    pos = max(0, min(40, int(20 - err / 0.01)))
                    barra = "".join("|" if i == 20 else ("#" if i == pos else "-") for i in range(41))
                    if abs(err) <= 0.03:
                        txt = "LISTO, presiona a"
                    elif err > 0:
                        txt = "inclinalo mas hacia ADELANTE"
                    else:
                        txt = "inclinalo mas hacia ATRAS"
                    linea = "linea OK" if abs(th) < 0.08 else ("linea: muevelo a la DERECHA/IZQUIERDA, theta=%+.2f" % th)
                    sys.stdout.write(f"\r  alpha={al:+.3f}  atras [{barra}] adelante   {txt}   | {linea}\033[K")
                    sys.stdout.flush()
                continue
            estado["iu"] = iu
            estado["n_sat"] = estado.get("n_sat", 0) + 1 if (abs(ul) >= 10.9 and abs(ur) >= 10.9) else 0
            vf = estado.get("v_f"); estado["v_f"] = v if vf is None else vf + 0.1 * (v - vf)
            if estado.get("corriendo"):
                estado["dist"] = estado.get("dist", 0.0) + v * 0.01
                if abs(al) >= 0.99:
                    estado["cayo"] = True
                if estado.get("ilc") is not None and not estado.get("cayo"):
                    estado["ilc"].frame(estado["dist"], vd, th, al, ul, ur)
                af = estado.get("alpha_f")
                estado["alpha_f"] = al if af is None else af + 0.2 * (al - af)
            with lock:
                if estado["f"] is not None:
                    t = estado["n"] * 0.01
                    estado["f"].write(f"{t:.2f}\t{al:.3f}\t{th:.3f}\t{v:.3f}\t{vd:.3f}\t{wl:.3f}\t{wr:.3f}\t{ul:.3f}\t{ur:.3f}\n")
                    estado["fx"].write(f"{t:.2f}\t{acc:.4f}\t{iu:.4f}\n")
                    estado["n"] += 1
                    if time.time() - ult_print > 0.25:
                        ult_print = time.time()
                        sys.stdout.write(f"\r  t={t:6.2f}  alpha={al:+.3f}  theta={th:+.3f}  v={v:+.3f}  uL={ul:+6.2f}  uR={ur:+6.2f}\033[K")
                        sys.stdout.flush()


def main():
    estado["sock"] = conectar()
    threading.Thread(target=lector, daemon=True).start()
    fd = sys.stdin.fileno()
    viejo = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        while True:
            c = sys.stdin.read(1).lower()
            if c == "a":
                if estado["armado"]:
                    start()
                elif estado["corriendo"]:
                    p("Ya esta corriendo; presiona s para detener.")
                else:
                    armar()
            elif c == "s":
                stop()
            elif c == "c":
                calibrar()
            elif c == "m":
                prueba_motores()
            elif c == "p":
                if estado["corriendo"]:
                    p("Primero deten la corrida (s).")
                else:
                    estado["prueba"] = "pulsos"
                    p("La siguiente corrida sera PRUEBA DE PULSOS en su lugar: ponlo en piso plano, a = armar, a = start, s a los ~30 s.")
            elif c == "q":
                break
    finally:
        estado["salir"] = True
        if estado["corriendo"] or estado["armado"]:
            stop("salida")
        termios.tcsetattr(fd, termios.TCSADRAIN, viejo)
        try:
            estado["sock"].close()
        except Exception:
            pass
        print("\nAdios.")


if __name__ == "__main__":
    main()
