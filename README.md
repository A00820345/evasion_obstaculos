# Actividad 4.2 — Evasión de Obstáculos por Seguimiento de Pared

Equipo 24 — Maestría en Inteligencia Artificial Aplicada / Navegación Autónoma
Tecnológico de Monterrey

| Integrante                  | Matrícula |
|:----------------------------|:---------:|
| Rafael Sánchez Marmolejo    | A00820345 |
| Alonso Rojas Loreto         | A01706755 |
| Tonatiuh Salas Ortiz        | A01080251 |
| Mario Sánchez Valtierra     | A01797169 |

## Objetivo

Incorporar el **algoritmo de seguimiento de pared (wall following) por la derecha**
como mecanismo de evasión de obstáculos sobre un vehículo autónomo que parte de un
**seguidor de línea con control PID** (solución de la Actividad 2.1).

## Estructura del proyecto

```
Actividad 4.2 - Evasión de obstáculos/
├── README.md                              ← este archivo
├── 21siguelalinea.py                      ← controlador base de la Actividad 2.1 (referencia)
├── MR4010_Actividad_4_2/                  ← proyecto Webots del profesor (modificado)
│   ├── worlds/
│   │   └── city_2025a.wbt                 ← mundo del profesor + recognition + 3 sensores derechos
│   └── controllers/
│       └── vehicle/
│           ├── vehicle.py                 ← controlador: seguir línea + evasión (máquina de estados)
│           └── runtime.ini                ← apunta a una Python con numpy + opencv
└── reporte/
    └── Actividad_4.2_Evasión_obstáculos_Equipo24.(ipynb|pdf)   ← entregable
```

## 1. Qué se modificó del mundo del profesor

Partimos de `MR4010_Actividad_4_2/worlds/city_2025a.wbt` tal como lo compartió el
profesor (cuatro autobuses estáticos `controller "<none>"` con colores de detección
ya definidos, `BmwX5` con `SickLms291`, `Camera`, `Display`, `GPS` y `Gyro`). Sólo se
agregaron los elementos que pide la actividad, **sin tocar el escenario ni la ruta**:

1. **Nodo `Recognition` en la cámara onboard** (paso del enunciado). Detecta cualquier
   `Solid` con `recognitionColors` no vacío; el PROTO `Bus` ya expone su `color` como
   `recognitionColors`, por lo que los 4 autobuses aparecen en
   `camera.getRecognitionObjects()` con `getModel() == "bus"`.
2. **`DEF VEHICLE`** sobre el `BmwX5` y su `controller` cambiado a `"vehicle"`.
3. **Tres sensores de distancia genéricos de un solo rayo** (`type "generic"`,
   `numberOfRays 1`) en el **costado derecho**, montados dentro de `sensorsSlotCenter`
   y desplazados a `-y` (derecha del vehículo):

   | Sensor              | `translation` (x,y,z) | Posición       |
   |:--------------------|:---------------------:|:---------------|
   | `ds_right_front`    | `2.0  -1.0  0.3`      | delantero      |
   | `ds_right_mid`      | `0.3  -1.0  0.3`      | central        |
   | `ds_right_rear`     | `-1.2 -1.0  0.3`      | trasero (*el último*) |

   Cada uno usa `rotation 0 0 1 -1.5708` (−90° sobre `z`) para apuntar su rayo (`+x`
   local) hacia `-y` = costado derecho, y un `lookupTable [0 0 0, 10 10 0]` que
   **devuelve la distancia real en metros** (0–10 m) y satura en 10 m cuando no hay
   obstáculo. El sensor **rear** es "el último": cuando queda libre, el vehículo ya
   rebasó por completo el autobús.

> Convención de ejes del vehículo en Webots: **+x adelante, +y izquierda, +z arriba**,
> por lo tanto el costado derecho es **−y**. La dirección de Ackermann
> (`Driver.setSteeringAngle`) es **positiva hacia la derecha** (el yaw disminuye).

## 2. Sensores y su lectura en el controlador

| Sensor              | Device name     | API usada                                   | Para qué |
|:--------------------|:----------------|:--------------------------------------------|:---------|
| Cámara + Recognition| `camera`        | `recognitionEnable`, `getRecognitionObjects`| Identificar el autobús de enfrente y su color |
| LiDAR SickLms291    | `Sick LMS 291`  | `enable`, `getRangeImage`                    | Distancia al autobús (ventana central ≈30°) |
| Giroscopio          | `gyro`          | `enable`, `getValues()[2]`                   | Integrar el rumbo (yaw) y guardarlo/recuperarlo |
| Distancia derecho ×3| `ds_right_*`    | `enable`, `getValue`                         | Seguimiento de pared por la derecha |

- **LiDAR:** el `SickLms291` tiene FOV fijo de 180° (180 rayos ⇒ ≈1°/rayo). La apertura
  de **30°** que pide la actividad se emula leyendo sólo los rayos centrales (±15
  alrededor del rayo central, que apunta al frente) y tomando el **mínimo** como
  distancia al obstáculo de enfrente.
- **Giroscopio:** `getValues()` devuelve la velocidad angular `[wx, wy, wz]` en rad/s.
  El rumbo se integra cada paso: `heading += wz * dt`, con `dt = timestep/1000`.

## 3. Algoritmo de evasión (máquina de estados)

El controlador implementa los **pasos del enunciado** como una máquina de estados.
Cada transición imprime un mensaje en consola etiquetado `PASO 1…5` para la evidencia
del video.

```
 LINE_FOLLOW ──(bus reconocido [P1] + LiDAR < umbral [P2] ⇒ guardar rumbo [P3])──▶ EVADE
 EVADE       ──(seguimiento de pared derecha [P4]; sensor REAR libre [P5])──────▶ RECOVER
 RECOVER     ──(rumbo recuperado ≈ guardado [P5])───────────────────────────────▶ LINE_FOLLOW
```

1. **PASO 1 — Reconocimiento:** la cámara identifica el objeto de enfrente como `bus`
   (centrado en la imagen) y deduce su ID por color. Se imprime en consola.
2. **PASO 2 — LiDAR:** se imprime la distancia al autobús medida por el LiDAR.
3. **PASO 3 — Umbral + guardar rumbo:** cuando el LiDAR baja del umbral
   (`LIDAR_STOP_DIST`, definido por el equipo), el coche deja de seguir la línea y
   **guarda el rumbo** (ángulo en z del giroscopio).
4. **PASO 4 — Seguimiento de pared derecha:** el coche maniobra rodeando el autobús
   por la derecha mientras lee los tres sensores del costado derecho. La maniobra se
   controla por **objetivos de rumbo** (giroscopio), que es estable: primero **se
   desvía a la izquierda** hasta `SWERVE_ANGLE_DEG` (sub-fase *OUT*, el autobús queda a
   la derecha) y luego mantiene un **rumbo paralelo** al original para avanzar pegado al
   costado del autobús (sub-fase *PASS*). Una salvaguarda anticolisión gira fuerte a la
   izquierda si algún sensor cae por debajo de `WALL_MIN_DIST`.
5. **PASO 5 — Fin + recuperación:** cuando el **último** sensor (rear), tras haber
   detectado el autobús, indica que ya no hay obstáculo a la derecha, el coche avanza y
   **recupera el rumbo guardado** con el giroscopio; al alinearse (dentro de
   `HEAD_TOL_DEG`), **reanuda el seguimiento de línea**.

### Parámetros definidos por el equipo (tuneables en `vehicle.py`)

| Constante            | Valor  | Significado |
|:---------------------|:------:|:------------|
| `LIDAR_STOP_DIST`    | 15.0 m | Distancia frontal que dispara la evasión |
| `LIDAR_FOV_WINDOW_DEG`| 30°   | Apertura efectiva leída del LiDAR |
| `MIN_BUS_BBOX_H_FRAC`| 0.20   | Alto mínimo del bbox del bus (cercanía) para considerarlo "de enfrente" |
| `SWERVE_ANGLE_DEG`   | 38°    | Cuánto se desvía a la izquierda para rodear el autobús |
| `K_HEADING`          | 1.3    | Ganancia P del control de rumbo (evasión y recuperación) |
| `WALL_CLEAR_DIST`    | 5.0 m  | Lectura ≥ esto ⇒ "no hay obstáculo a la derecha" |
| `WALL_MIN_DIST`      | 1.3 m  | Más cerca que esto ⇒ corrige fuerte a la izquierda (anti-colisión) |
| `HEAD_TOL_DEG`       | 5.0°   | Tolerancia para dar el rumbo por recuperado |
| `EVADE_MIN_S`        | 1.2 s  | Tiempo mínimo en evasión (evita rebotes por transitorios) |
| `CRUISE/EVADE/RECOVER_SPEED` | 30/16/20 km/h | Velocidades por estado |

## 4. Cómo ejecutar

1. Abrir Webots (R2023b o superior — el mundo usa PROTOs R2023b/R2025a).
2. `File → Open World…` → `MR4010_Actividad_4_2/worlds/city_2025a.wbt`.
3. El `BmwX5` ya tiene `controller "vehicle"`; Webots ejecuta
   `MR4010_Actividad_4_2/controllers/vehicle/vehicle.py` automáticamente.
4. `runtime.ini` fuerza una Python con `numpy` + `opencv-python`. En otra máquina,
   apuntar `COMMAND` a cualquier Python 3.12 con `pip install numpy opencv-python`.
5. Pulsar **Play**. El coche arranca en modo autónomo siguiendo la línea y evade los
   autobuses por sí solo. La imagen procesada (overlay de estado, LiDAR y sensores) se
   muestra en el `Display` "display_image" del coche.

### Teclas

| Tecla   | Acción                                  |
|:--------|:----------------------------------------|
| ↑ / ↓   | Subir/bajar la velocidad de crucero     |
| `O`     | Alternar modo autónomo / manual         |
| `A`     | Screenshot de la cámara                 |

## 5. Entregables

- **Reporte (PDF):** `reporte/Actividad_4.2_Evasión_obstáculos_Equipo24.pdf`
- **Controlador comentado:** [MR4010_Actividad_4_2/controllers/vehicle/vehicle.py](MR4010_Actividad_4_2/controllers/vehicle/vehicle.py)
- **Mundo modificado:** [MR4010_Actividad_4_2/worlds/city_2025a.wbt](MR4010_Actividad_4_2/worlds/city_2025a.wbt)
- **Video YouTube:** https://www.youtube.com/watch?v=J3cpgEKWQx8
- **Repositorio GitHub:** https://github.com/A00820345/evasion_obstaculos

## 6. Declaración de uso de IA

Conforme a la política de la actividad, se declara el uso de herramientas de
inteligencia artificial:

- **Anthropic. (2026). Claude (Opus 4.8) [Modelo de lenguaje grande].** Utilizado para
  *generación de código, depuración y verificación de la API de Webots* (sintaxis del
  nodo `Recognition`, slots del `BmwX5`, lectura del `SickLms291`/`Gyro`, semántica del
  `lookupTable` del `DistanceSensor`). https://claude.ai

La responsabilidad final sobre el contenido recae en el equipo, que revisó, ajustó y
validó el código y los parámetros presentados.

## 7. Referencias

- Venturi, L. & Korda, K. (2020). *Hands-On Vision and Behavior for Self-Driving Cars*,
  Cap. 5 y 6. Packt Publishing.
- Ranjan, S. & Senthamilarasu, S. (2020). *Applied Deep Learning and Computer Vision
  for Self-Driving Cars*, Cap. 3 y 6. Packt Publishing.
- Cyberbotics. *Recognition / Camera / Lidar / DistanceSensor / Gyro Reference*.
  https://cyberbotics.com/doc/reference/recognition
- Cyberbotics. *Driver Library (Python)*. https://cyberbotics.com/doc/automobile/driver-library
