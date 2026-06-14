# Guion del video — Actividad 4.2 (Evasión de obstáculos)
**Equipo 24 — Navegación Autónoma, Tec de Monterrey**
Duración objetivo: **< 5:00**. Cuatro participantes, ~1:10 cada uno.
Sube el video a YouTube y pega el enlace en el reporte.

> Convención: **[PANTALLA]** = qué se muestra/graba; **[VOZ]** = qué se narra.
> Mantengan Webots en *real-time* (no *fast*) para que se aprecie la maniobra, y con
> la **consola visible** (ahí aparecen los mensajes `PASO 1…5`) y el **Display**
> "display_image" del coche a la vista (muestra estado, LiDAR y sensores).

---

## 0:00 – 0:25 · Introducción — **Rafael Sánchez Marmolejo**
- **[PANTALLA]** Portada / mundo `city_2025a.wbt` abierto en Webots, mostrando el
  `BmwX5` y un autobús al fondo.
- **[VOZ]** "Somos el Equipo 24. En la Actividad 4.2 partimos del seguidor de línea
  con PID de la Actividad 2.1 y le agregamos **evasión de obstáculos por seguimiento
  de pared a la derecha**. El vehículo usa cámara con reconocimiento, LiDAR,
  giroscopio y tres sensores de distancia en el costado derecho. Les mostramos los
  cinco pasos del algoritmo."

## 0:25 – 1:35 · Sensores + Pasos 1 y 2 — **Rafael Sánchez Marmolejo**
- **[PANTALLA]** Árbol de la escena: el nodo `Recognition` en la cámara, el
  `SickLms291`, el `Gyro`, y los 3 `DistanceSensor` (`ds_right_front/mid/rear`).
  Luego **Play**: el coche sigue la línea amarilla hasta acercarse a un autobús.
- **[VOZ]**
  - "Agregamos un **nodo Recognition** a la cámara. Como cada autobús ya trae su color
    de detección, la cámara los reconoce: `getModel()` devuelve *bus* y por el color
    sabemos cuál de los cuatro es."
  - **PASO 1:** señalar en consola `PASO 1-2 Bus N reconocido…` y el recuadro verde
    sobre el autobús en la imagen de la cámara.
  - **PASO 2:** "El **LiDAR** (apertura efectiva de 30°) mide la distancia al autobús;
    aquí se ve impresa en consola y en el Display."

## 1:35 – 2:45 · Paso 3 (umbral + guardar rumbo) — **Alonso Rojas Loreto**
- **[PANTALLA]** Momento en que el LiDAR baja de **15 m**: el estado del Display
  cambia de `LINE_FOLLOW` a `EVADE`; en consola aparece `PASO 3 … Rumbo guardado = …`.
- **[VOZ]**
  - "Definimos un **umbral de 15 metros**. En cuanto el LiDAR lo cruza, el coche
    **deja de seguir la línea** y arranca la evasión."
  - **PASO 3:** "Justo en ese instante leemos el **giroscopio** e integramos su
    velocidad angular en z para **guardar el rumbo** que traía el coche. Ese rumbo lo
    recuperaremos al final."
- **[VOZ – cierre]** Explicar brevemente por qué importa guardar el rumbo: para volver
  a la trayectoria original tras rodear el obstáculo.

## 2:45 – 3:55 · Paso 4 (seguimiento de pared derecha) — **Tonatiuh Salas Ortiz**
- **[PANTALLA]** La maniobra: el coche sale a la izquierda (*pull-out*) y luego
  avanza paralelo al autobús; en el Display se ven las lecturas
  `R F# M# R#` de los tres sensores derechos cambiando.
- **[VOZ]**
  - "Cada sensor derecho es **genérico, de un solo rayo**, con su *lookup table*
    ajustada para devolver metros."
  - **PASO 4:** "El **seguimiento de pared** se ejecuta con objetivos de rumbo: el
    coche primero **se desvía a la izquierda** un ángulo fijo (≈38°) para dejar el
    autobús a la derecha, y luego mantiene un **rumbo paralelo** para avanzar pegado a
    su costado, leyendo los tres sensores derechos. Una salvaguarda lo aparta si se
    acerca demasiado, así que rebasa el autobús sin chocarlo."

## 3:55 – 4:40 · Paso 5 (fin + recuperar rumbo) + seguidor de línea — **Mario Sánchez Valtierra**
- **[PANTALLA]** El coche rebasa el autobús: el sensor **rear** queda libre, el estado
  pasa `EVADE → RECOVER → LINE_FOLLOW` (consola `PASO 5 …`), y el coche **retoma la
  línea amarilla** y sigue su ruta.
- **[VOZ]**
  - **PASO 5:** "El algoritmo termina cuando el **último sensor (el trasero)** indica
    que ya no hay obstáculo a la derecha. Entonces el coche avanza y, con el
    giroscopio, **recupera el rumbo que guardó** antes de la evasión."
  - "Al alinearse, **vuelve al seguimiento de línea con PID** — aquí se ve que sigue
    operando como seguidor de línea, tal como se pide."

## 4:40 – 5:00 · Cierre — **Mario Sánchez Valtierra** (los 4 en pantalla si se puede)
- **[VOZ]** "En resumen: reconocimiento del autobús, medición con LiDAR, disparo por
  umbral guardando el rumbo, seguimiento de pared derecha y recuperación del rumbo
  para retomar la línea. Declaramos el uso de IA (Claude Opus 4.8) para generación de
  código y verificación de la API de Webots. Gracias."

---

### Checklist de evidencia (rúbrica: video 30 pts)
- [ ] Participan los **4** integrantes y se les escucha explicar.
- [ ] **Paso 1:** reconocimiento muestra "bus" (consola/Display).
- [ ] **Paso 2:** LiDAR imprime la distancia al autobús.
- [ ] **Paso 3:** al cruzar el umbral, se lee el giroscopio y se **guarda el rumbo**.
- [ ] **Paso 4:** seguimiento de pared leyendo los sensores derechos.
- [ ] **Paso 5:** sensor trasero libre → **recupera rumbo** → retoma la línea.
- [ ] Se demuestra que **sigue funcionando como seguidor de línea**.
- [ ] Duración **< 5 min**. Enlace de YouTube pegado en el reporte.
