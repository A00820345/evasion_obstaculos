# =============================================================================
#  Controlador del vehiculo - Webots
#  Actividad 4.2 - Evasion de obstaculos por seguimiento de pared  (Equipo 24)
#
#  Parte del controlador base de la Actividad 2.1 (21siguelalinea.py): un
#  SEGUIDOR DE LINEA con control PID que usa la camara onboard para mantener el
#  coche sobre la linea amarilla/blanca del camino.
#
#  A esa base se le agregan los sensores y la logica de EVASION DE OBSTACULOS:
#
#    1. RECONOCIMIENTO (Recognition sobre la camara): identifica el objeto de
#       enfrente como "bus" y, por su color, deduce cual de los 4 autobuses es.
#    2. LiDAR (SickLms291): mide la distancia al autobus de enfrente leyendo una
#       ventana central de +/-15 grados (≈30 grados de apertura).
#    3. GIROSCOPIO (Gyro): se integra su velocidad angular en z para llevar el
#       rumbo (heading) del coche; al iniciar la evasion se GUARDA ese rumbo.
#    4. 3 SENSORES DE DISTANCIA genericos de un solo rayo en el costado DERECHO
#       (front / mid / rear) para el algoritmo de SEGUIMIENTO DE PARED por derecha.
#
#  Maquina de estados (cada paso queda registrado en consola para el video):
#
#       LINE_FOLLOW  --(bus reconocido + LiDAR < umbral)-->  EVADE
#       EVADE        --(sensor REAR derecho libre)-------->  RECOVER
#       RECOVER      --(rumbo recuperado ≈ guardado)------>  LINE_FOLLOW
#
#  Convencion de ejes del vehiculo (Webots automobile):
#       +x adelante,  +y izquierda,  +z arriba   ->  costado derecho = -y
#  Convencion de direccion (Driver.setSteeringAngle):
#       angulo > 0  => giro a la DERECHA  (rumbo/yaw disminuye)
#       angulo < 0  => giro a la IZQUIERDA (rumbo/yaw aumenta)
# =============================================================================

import os
import sys
import platform
import time
from datetime import datetime


# -----------------------------------------------------------------------------
# Bootstrap portable de los bindings de Webots (mismo patron que la Actividad 4.1)
# -----------------------------------------------------------------------------
def _bootstrap_webots():
    system = platform.system()
    explicit = os.environ.get("WEBOTS_HOME")
    candidates = []
    if explicit:
        candidates.append(explicit)
    if system == "Darwin":
        candidates += [
            os.path.expanduser("~/Applications/Webots.app"),
            "/Applications/Webots.app",
        ]
    elif system == "Linux":
        candidates += ["/usr/local/webots", "/snap/webots/current/usr/share/webots"]
    elif system == "Windows":
        candidates += [r"C:\Program Files\Webots"]

    for base in candidates:
        if system == "Darwin":
            py_path = os.path.join(base, "Contents", "lib", "controller", "python")
        else:
            py_path = os.path.join(base, "lib", "controller", "python")
        if os.path.isdir(py_path):
            os.environ["WEBOTS_HOME"] = base
            if py_path in sys.path:
                sys.path.remove(py_path)
            sys.path.insert(0, py_path)
            return base
    return None


_bootstrap_webots()

import numpy as np                                              # noqa: E402
import cv2                                                      # noqa: E402

from controller import Display, Keyboard                        # noqa: E402
from vehicle import Car                                         # noqa: E402


# =============================================================================
# CONFIGURACION  (todos los umbrales son "definidos por el equipo" y tuneables)
# =============================================================================

# --- Velocidades (km/h) ---
CRUISE_SPEED = 30        # crucero normal mientras sigue la linea
EVADE_SPEED = 16         # mas lento durante la maniobra de evasion (mas control)
RECOVER_SPEED = 20       # al recuperar rumbo y reenganchar la linea
SPEED_INCR = 5           # paso de la tecla UP/DOWN
MAX_SPEED = 80

# --- Direccion (rad de angulo de Ackermann) ---
MAX_STEER_LINE = 0.10    # limite de giro suave del seguidor de linea (como Act 2.1)
MAX_STEER_EVADE = 0.50   # limite de giro amplio para maniobrar en la evasion

# --- PID del seguidor de linea (heredado de 21siguelalinea.py) ---
KP_LINE = 0.008
KI_LINE = 0.0
KD_LINE = 0.002

# --- LiDAR (umbral de disparo de la evasion) ---
# Distancia (m) al autobus de enfrente por debajo de la cual dejamos de seguir
# la linea y arrancamos la evasion. El SickLms291 satura en su maxRange (80 m)
# cuando no hay nada enfrente.
LIDAR_FOV_WINDOW_DEG = 30.0   # apertura efectiva que leemos (la del enunciado)
LIDAR_STOP_DIST = 15.0        # m: bus "cerca" enfrente => iniciar evasion

# El autobus reconocido debe ocupar al menos esta fraccion del ALTO de la imagen
# para considerarlo "de enfrente y cercano". Evita dispararse por un autobus que
# se ve a lo lejos centrado en la imagen (bbox diminuto).
MIN_BUS_BBOX_H_FRAC = 0.20

# --- Sensores de distancia del costado derecho ---
# El lookupTable del .wbt mapea la lectura directamente a metros (0..10 m) y
# satura en 10 m cuando no hay obstaculo.
WALL_CLEAR_DIST = 5.0         # m: lectura >= esto  =>  "no hay obstaculo a la derecha"
WALL_MIN_DIST = 1.3           # m: mas cerca que esto del bus => corrige fuerte a la izquierda

# --- Control de rumbo (giroscopio) para la maniobra y la recuperacion ---
# La evasion se ejecuta con OBJETIVOS DE RUMBO (no persiguiendo una distancia fija,
# que hacia girar al coche en redondo). Convencion verificada en el simulador:
# steer<0 => giro IZQUIERDA => el yaw integrado AUMENTA; por eso para llevar el
# rumbo a un objetivo usamos steer = K_HEADING * (rumbo_actual - rumbo_objetivo).
SWERVE_ANGLE_DEG = 38.0       # cuanto se desvia a la izquierda para rodear el bus
                              # (mas angulo = mas holgura lateral al rebasar)
SWERVE_ANGLE = np.radians(SWERVE_ANGLE_DEG)  # en rad (el rumbo se lleva en rad)
K_HEADING = 1.3               # ganancia P del control de rumbo (evasion y recuperacion)
HEAD_TOL_DEG = 5.0            # |error de rumbo| < esto  =>  rumbo recuperado

# --- Salvaguarda: tiempo minimo en EVADE antes de poder darla por concluida
# (evita rebotes EVADE->RECOVER por una lectura transitoria) y tope superior. ---
EVADE_MIN_S = 1.2
EVADE_TIMEOUT_S = 25.0

# --- Teclado ---
DEBOUNCE_TIME = 0.15

# Colores de deteccion (recognitionColors) de los 4 autobuses, tal como estan
# definidos en city_2025a.wbt. Sirven para mapear un objeto reconocido -> ID de bus
# (getModel() devuelve "bus" para los cuatro, asi que el color es lo que los distingue).
BUS_COLORS = {
    1: (0.0313726, 0.121569, 0.419608),   # azul marino  -> vehicle(1)
    2: (1.0, 0.0, 0.0),                   # rojo         -> vehicle(2)
    3: (0.862745, 0.541176, 0.866667),    # violeta      -> vehicle(3)
    4: (0.180392, 0.760784, 0.494118),    # verde        -> vehicle(4)
}


# =============================================================================
# PERCEPCION 1/3 - CAMARA: seguidor de linea (adaptado de 21siguelalinea.py)
# =============================================================================
def get_image(camera):
    """Frame BGRA crudo de Webots -> BGR de OpenCV."""
    raw = camera.getImage()
    img = np.frombuffer(raw, np.uint8).reshape((camera.getHeight(), camera.getWidth(), 4))
    return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)


def lane_mask(image_bgr):
    """Mascara binaria de la linea amarilla + blanca del camino (HSV)."""
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, np.array([10, 80, 80]), np.array([45, 255, 255]))
    white = cv2.inRange(hsv, np.array([0, 0, 180]), np.array([180, 50, 255]))
    return cv2.bitwise_or(yellow, white)


def region_of_interest(mask):
    """Conserva solo la mitad inferior del frame (donde esta el camino cercano)."""
    h, w = mask.shape[:2]
    poly = np.array([[(0, h), (w, h), (w, int(h * 0.45)), (0, int(h * 0.45))]])
    region = np.zeros_like(mask)
    cv2.fillPoly(region, poly, 255)
    return cv2.bitwise_and(mask, region)


def line_error(lines, image_width):
    """Error lateral (px) entre el centro de la imagen y la(s) linea(s) detectadas.

    Replica la logica de la Actividad 2.1: descarta segmentos cortos u horizontales
    y promedia el desvio del punto medio de cada segmento respecto al centro.
    Devuelve (error, n_segmentos_validos). error > 0 => la linea esta a la derecha.
    """
    if lines is None:
        return 0.0, 0
    setpoint = image_width / 2.0
    acc = None
    n = 0
    for line in lines:
        x1, y1, x2, y2 = line[0]
        if x2 - x1 == 0:
            continue
        slope = (y2 - y1) / (x2 - x1)
        length = np.hypot(x2 - x1, y2 - y1)
        if length < 15 or abs(slope) < 0.2:   # ignora ruido y lineas horizontales
            continue
        mid = (x1 + x2) / 2.0
        err = mid - setpoint
        acc = err if acc is None else (acc + err) / 2.0
        n += 1
    return (acc if acc is not None else 0.0), n


# =============================================================================
# PERCEPCION 2/3 - LiDAR SickLms291: distancia al obstaculo de enfrente
# =============================================================================
def lidar_front_distance(lidar, window_deg):
    """Distancia minima (m) dentro de una ventana central de 'window_deg' grados.

    El SickLms291 tiene FOV fijo de 180 grados; 'window_deg' (≈30) se emula
    leyendo solo los rayos centrales. El rayo central apunta al frente (+x).
    """
    ranges = lidar.getRangeImage()
    if ranges is None:
        return float("inf")
    res = lidar.getHorizontalResolution()
    fov_deg = np.degrees(lidar.getFov())
    center = (res - 1) // 2
    half = max(1, int((window_deg / 2.0) * res / fov_deg))   # rayos a cada lado
    lo = max(0, center - half)
    hi = min(res, center + half + 1)
    window = [d for d in ranges[lo:hi] if d == d]            # descarta NaN
    return min(window) if window else float("inf")


# =============================================================================
# PERCEPCION 3/3 - RECONOCIMIENTO: ¿hay un autobus enfrente? ¿cual?
# =============================================================================
def _match_bus_id(rgb, tol=0.06):
    """Mapea un color RGB reconocido al ID (1..4) del autobus mas cercano en color."""
    best_id, best_d = None, tol
    for bus_id, c in BUS_COLORS.items():
        d = max(abs(rgb[0] - c[0]), abs(rgb[1] - c[1]), abs(rgb[2] - c[2]))
        if d < best_d:
            best_id, best_d = bus_id, d
    return best_id


def detect_bus_ahead(camera, img_width, img_height):
    """Busca objetos reconocidos cuyo modelo sea 'bus', centrados en la imagen y
    suficientemente GRANDES (cercanos), para tratarlos como "el autobus de enfrente"
    y no uno que se ve a lo lejos.

    Devuelve (bus_id|None, bbox|None). bbox = (x, y, w, h) en pixeles.
    """
    n = camera.getRecognitionNumberOfObjects()
    if n <= 0:
        return None, None
    objects = camera.getRecognitionObjects()
    cx_lo, cx_hi = img_width * 0.20, img_width * 0.80   # franja central de la imagen
    min_h = img_height * MIN_BUS_BBOX_H_FRAC            # alto minimo del bbox (cercania)
    best = None  # (area, bus_id, bbox)
    for i in range(n):
        obj = objects[i]
        model = obj.getModel()
        if isinstance(model, bytes):
            model = model.decode("utf-8", "ignore")
        if model != "bus":
            continue
        px, py = obj.getPositionOnImage()      # esquina sup-izq del bbox (px)
        sw, sh = obj.getSizeOnImage()          # ancho/alto del bbox (px)
        center_x = px + sw / 2.0
        if not (cx_lo <= center_x <= cx_hi):   # no esta centrado -> no es "el de enfrente"
            continue
        if sh < min_h:                         # demasiado lejos (bbox pequeno) -> ignorar
            continue
        rgb = None
        if obj.getNumberOfColors() >= 1:
            colors = obj.getColors()
            rgb = (colors[0], colors[1], colors[2])
        bus_id = _match_bus_id(rgb) if rgb else None
        area = sw * sh
        if best is None or area > best[0]:     # nos quedamos con el mas grande (mas cercano)
            best = (area, bus_id, (px, py, sw, sh))
    if best is None:
        return None, None
    return best[1], best[2]


# =============================================================================
# HUD - overlay informativo sobre el frame de la camara
# =============================================================================
STATE_COLORS = {
    "LINE_FOLLOW": (0, 220, 0),
    "EVADE": (0, 165, 255),
    "RECOVER": (0, 255, 255),
}


def draw_hud(frame, state, speed, steer, lidar_d, right, bus_id, bus_bbox, heading_deg):
    h, w = frame.shape[:2]
    color = STATE_COLORS.get(state, (200, 200, 200))

    # Recuadro del autobus reconocido
    if bus_bbox is not None:
        x, y, bw, bh = bus_bbox
        cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 1)
        tag = f"bus {bus_id}" if bus_id else "bus"
        cv2.putText(frame, tag, (x, max(y - 3, 9)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1, cv2.LINE_AA)

    # Linea 1: estado + velocidad
    cv2.putText(frame, f"{state}  {speed:>2}km/h  st={steer:+.2f}", (4, 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA)
    # Linea 2: LiDAR frontal
    ld = "inf" if lidar_d == float("inf") else f"{lidar_d:4.1f}"
    cv2.putText(frame, f"LiDAR {ld}m", (4, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    # Linea 3: sensores derechos F/M/R
    cv2.putText(frame, f"R F{right[0]:4.1f} M{right[1]:4.1f} R{right[2]:4.1f}", (4, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 200, 0), 1, cv2.LINE_AA)
    # Linea 4: rumbo
    cv2.putText(frame, f"yaw {heading_deg:+6.1f}", (4, h - 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (180, 180, 180), 1, cv2.LINE_AA)
    return frame


def push_to_display(display, frame_bgr):
    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    target = (display.getWidth(), display.getHeight())
    if (rgb.shape[1], rgb.shape[0]) != target:
        rgb = cv2.resize(rgb, target)
    ref = display.imageNew(rgb.tobytes(), Display.RGB, width=target[0], height=target[1])
    display.imagePaste(ref, 0, 0, False)
    display.imageDelete(ref)


# =============================================================================
# MAIN
# =============================================================================
def main():
    driver = Car()
    timestep = int(driver.getBasicTimeStep())
    dt = timestep / 1000.0

    # --- Dispositivos ---
    camera = driver.getDevice("camera")
    camera.enable(timestep)
    if camera.hasRecognition():
        camera.recognitionEnable(timestep)     # paso aparte de camera.enable()
        print("[vehicle] Recognition habilitado sobre la camara.")
    else:
        print("[vehicle] ADVERTENCIA: la camara NO tiene nodo Recognition.")

    display = driver.getDevice("display_image")

    lidar = driver.getDevice("Sick LMS 291")
    lidar.enable(timestep)
    lidar.enablePointCloud()

    gyro = driver.getDevice("gyro")
    gyro.enable(timestep)

    ds_front = driver.getDevice("ds_right_front")
    ds_mid = driver.getDevice("ds_right_mid")
    ds_rear = driver.getDevice("ds_right_rear")
    for ds in (ds_front, ds_mid, ds_rear):
        ds.enable(timestep)

    keyboard = driver.getKeyboard()
    keyboard.enable(timestep)

    print("[vehicle] Controlador de evasion iniciado (Equipo 24, Act 4.2).")
    print("[vehicle] Teclas:  UP/DOWN velocidad   O autonomo ON/OFF   A screenshot")

    # --- Estado ---
    state = "LINE_FOLLOW"
    autonomous = True
    speed = CRUISE_SPEED
    steer = 0.0
    integral = 0.0
    prev_error = 0.0
    heading = 0.0           # rumbo integrado del giroscopio (rad)
    saved_heading = 0.0     # rumbo guardado al iniciar la evasion (rad)
    engaged_wall = False    # algun sensor derecho llego a detectar el bus
    rear_seen = False       # el sensor trasero llego a DETECTAR el bus (clave para salir)
    evade_phase = "OUT"     # sub-fase de la evasion: "OUT" (salir) -> "PASS" (rebasar)
    evade_t0 = 0.0
    last_press = {}

    def log_state(msg):
        stamp = datetime.now().strftime("%H:%M:%S")
        print(f"[{stamp}] {msg}")

    while driver.step() != -1:
        now = time.time()

        # ---------------- PERCEPCION (cada paso) ----------------
        frame = get_image(camera)
        h, w = frame.shape[:2]

        # Giroscopio -> integra rumbo SIEMPRE (para poder guardarlo/recuperarlo).
        # El primer paso puede devolver NaN; lo ignoramos para no envenenar heading.
        wz = gyro.getValues()[2]
        if not np.isnan(wz):
            heading += wz * dt

        # LiDAR frontal
        lidar_d = lidar_front_distance(lidar, LIDAR_FOV_WINDOW_DEG)

        # Sensores derechos (metros gracias al lookupTable)
        right = (ds_front.getValue(), ds_mid.getValue(), ds_rear.getValue())

        # Reconocimiento de autobus enfrente
        bus_id, bus_bbox = detect_bus_ahead(camera, w, h)

        # Seguidor de linea (siempre lo calculamos; solo se aplica en LINE_FOLLOW)
        mask = region_of_interest(lane_mask(frame))
        edges = cv2.Canny(mask, 50, 150)
        lines = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold=10,
                                minLineLength=10, maxLineGap=50)
        error, n_lines = line_error(lines, w)

        # ---------------- MAQUINA DE ESTADOS ----------------
        if not autonomous:
            steer = 0.0
            # (en modo manual el coche solo responde a la velocidad del teclado)

        elif state == "LINE_FOLLOW":
            # --- PID sobre el error de la linea ---
            integral += error
            derivative = error - prev_error
            steer = KP_LINE * error + KI_LINE * integral + KD_LINE * derivative
            steer = float(np.clip(steer, -MAX_STEER_LINE, MAX_STEER_LINE))
            prev_error = error
            speed = CRUISE_SPEED if n_lines > 0 else max(CRUISE_SPEED - 10, 10)

            # PASO 1+2: bus reconocido enfrente y LiDAR por debajo del umbral
            if bus_id is not None and lidar_d < LIDAR_STOP_DIST:
                saved_heading = heading                 # PASO 3: guardar rumbo (gyro)
                engaged_wall = False
                rear_seen = False
                evade_phase = "OUT"
                evade_t0 = now
                integral = 0.0
                state = "EVADE"
                log_state(f"PASO 1-2  Bus {bus_id} reconocido a {lidar_d:.1f} m (LiDAR).")
                log_state(f"PASO 3    Umbral {LIDAR_STOP_DIST} m alcanzado -> EVADE. "
                          f"Rumbo guardado = {np.degrees(saved_heading):+.1f} deg.")

        elif state == "EVADE":
            # PASO 4: rodear el bus por la DERECHA con OBJETIVOS DE RUMBO (giroscopio),
            # leyendo los sensores del costado derecho para situar al bus y decidir el fin.
            # (Controlar por rumbo es estable; perseguir una distancia lateral fija contra
            #  una "pared" discreta como un bus hacia girar al coche en redondo.)
            speed = EVADE_SPEED
            detecting = [d for d in right if d < WALL_CLEAR_DIST]
            if detecting:
                engaged_wall = True
                if right[2] < WALL_CLEAR_DIST:
                    rear_seen = True                    # el sensor trasero LLEGO a ver el bus

            if evade_phase == "OUT":
                # Salir a la IZQUIERDA hasta ~SWERVE_ANGLE respecto al rumbo guardado
                # (asi el bus queda a la derecha). 'target' por encima del rumbo guardado.
                target = saved_heading + SWERVE_ANGLE
                if (heading - saved_heading) >= 0.9 * SWERVE_ANGLE:
                    evade_phase = "PASS"
                    log_state(f"PASO 4    Desviado {np.degrees(heading - saved_heading):+.0f} deg, "
                              f"rebaso en paralelo (der F/M/R = "
                              f"{right[0]:.1f}/{right[1]:.1f}/{right[2]:.1f} m).")
            else:  # PASS: rumbo PARALELO al original, avanzando pegado al costado del bus
                target = saved_heading

            # steer = K*(rumbo_actual - objetivo): steer>0 gira a la derecha (baja el yaw),
            # steer<0 gira a la izquierda (sube el yaw). Verificado en el simulador.
            steer = K_HEADING * (heading - target)
            # Seguridad de seguimiento de pared: si el bus queda demasiado cerca a la
            # derecha, forzar giro a la izquierda para no rozarlo.
            if engaged_wall and min(right) < WALL_MIN_DIST:
                steer = -MAX_STEER_EVADE
            steer = float(np.clip(steer, -MAX_STEER_EVADE, MAX_STEER_EVADE))

            # PASO 5: ya en fase PASS, el ULTIMO sensor (rear) que LLEGO a ver el bus
            # queda libre => el coche rebaso por completo el obstaculo.
            if (evade_phase == "PASS" and rear_seen and right[2] >= WALL_CLEAR_DIST
                    and (now - evade_t0) > EVADE_MIN_S):
                state = "RECOVER"
                log_state("PASO 5    Sensor REAR libre tras rebasar el bus -> RECOVER.")
            elif now - evade_t0 > EVADE_TIMEOUT_S:
                state = "RECOVER"
                log_state("PASO 5    (timeout de evasion) -> RECOVER.")

        elif state == "RECOVER":
            # PASO 5 (cont.): avanzar y recuperar el rumbo guardado con el gyro.
            speed = RECOVER_SPEED
            err_head = saved_heading - heading
            # steer = K_HEADING*(heading - saved): si heading<saved hay que subir el
            # rumbo -> giro a la izquierda (steer<0); y viceversa.
            steer = float(np.clip(K_HEADING * (heading - saved_heading),
                                  -MAX_STEER_EVADE, MAX_STEER_EVADE))
            if abs(np.degrees(err_head)) < HEAD_TOL_DEG:
                state = "LINE_FOLLOW"
                integral = 0.0
                prev_error = 0.0
                log_state(f"PASO 5    Rumbo recuperado ({np.degrees(heading):+.1f} deg) "
                          f"-> reanuda SEGUIMIENTO DE LINEA.")

        # ---------------- HUD + display ----------------
        annotated = draw_hud(frame.copy(), state if autonomous else "MANUAL",
                             speed, steer, lidar_d, right, bus_id, bus_bbox,
                             np.degrees(heading))
        push_to_display(display, annotated)

        # ---------------- TECLADO ----------------
        key = keyboard.getKey()
        if key != -1 and (key not in last_press or now - last_press[key] >= DEBOUNCE_TIME):
            last_press[key] = now
            if key == keyboard.UP:
                speed = min(speed + SPEED_INCR, MAX_SPEED)
                print(f"[vehicle] speed -> {speed}")
            elif key == keyboard.DOWN:
                speed = max(speed - SPEED_INCR, 0)
                print(f"[vehicle] speed -> {speed}")
            elif key == ord('O'):
                autonomous = not autonomous
                state = "LINE_FOLLOW"
                speed = CRUISE_SPEED if autonomous else 0
                print(f"[vehicle] Autonomo {'ON' if autonomous else 'OFF'}")
            elif key == ord('A'):
                stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
                fname = os.path.join(os.getcwd(), f"screenshot_{stamp}.png")
                camera.saveImage(fname, 1)
                print(f"[vehicle] Screenshot guardado: {fname}")

        # ---------------- ACTUACION ----------------
        driver.setSteeringAngle(steer)
        driver.setCruisingSpeed(speed)


if __name__ == "__main__":
    main()
