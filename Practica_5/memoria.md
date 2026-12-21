# Exploración autónoma y construcción de un mapa con láser

## Objetivo

El objetivo de esta práctica es que el robot **explore un entorno desconocido y construya un mapa de ocupación** a partir de las distancias que mide el láser. Para situar cada medida en el mapa, utilizo la posición y la orientación del robot en el simulador.

Por ejemplo, si el láser detecta una pared a 2 m por delante, el rayo aporta dos datos. El espacio que ha recorrido hasta la pared está libre y en el punto de impacto hay un obstáculo. La zona que queda detrás de la pared sigue sin observarse desde esa posición. A partir de estas observaciones, el robot decide hacia dónde moverse para descubrir nuevas zonas.

## Componentes

- **Sensor láser.** Obtengo las distancias con `HAL.getLaserData()`. Utilizo el escaneo para construir el mapa y las medidas frontales para comprobar si el robot puede avanzar.
- **Sistema de posicionamiento.** Mediante `HAL.getPose3d()` obtengo las coordenadas `x` e `y` del robot y su orientación `yaw`.
- **Mapa de ocupación.** Represento el entorno con una imagen de **970 filas y 1500 columnas**. Inicialmente todos los píxeles tienen el valor `127`, que corresponde al espacio desconocido.
- **Sistema de movimiento.** Controlo la velocidad lineal con `HAL.setV()` y la velocidad angular con `HAL.setW()`.
- **Interfaz de visualización.** Utilizo `WebGUI.poseToMap()` para convertir posiciones a píxeles y `WebGUI.setUserMap()` para mostrar el mapa actualizado.

La implementación está realizada en **Python**. Utilizo NumPy para trabajar con el mapa, OpenCV para ampliar el contorno de los obstáculos y una cola `deque` para realizar la búsqueda en anchura.

## Métodos auxiliares

### 1. Conversión de coordenadas con `coordenadas()` y `a_mapa()`

Para planificar los movimientos utilizo una cuadrícula con un paso de **0,30 m**. La celda `(0, 0)` coincide con la posición inicial del robot. Con `coordenadas()` obtengo la posición en metros de cualquier celda.

```python
def coordenadas(celda):
    return origen_x + celda[0] * PASO, origen_y + celda[1] * PASO
```

Por ejemplo, la celda `(1, 0)` está 30 cm en la dirección positiva del eje X respecto al punto de partida. Para consultar qué hay en esa posición de la imagen, utilizo `a_mapa()`.

```python
def a_mapa(x, y):
    mx, my = WebGUI.poseToMap(x, y, 0)[:2]
    return round(mx), round(my)
```

La función devuelve las coordenadas en el orden `(x, y)`. Al acceder a la imagen utilizo `user_map[y, x]` porque en NumPy se indica primero la fila y después la columna.

### 2. Actualización de un píxel con `update_value()`

Cada píxel acumula las observaciones que recibe. Para actualizarlo, convierto su intensidad a una probabilidad de **espacio libre** y la combino con la nueva medida.

```python
p = max(1 / 255, min(float(user_map[y, x]) / 255, 254 / 255))
p = p * value / (p * value + (1 - p) * (1 - value))
```

Utilizo `value = 0.7` cuando el rayo atraviesa el píxel y `value = 0.3` cuando termina en un obstáculo. Así, un píxel se aclara si varios rayos lo atraviesan y se oscurece si acumula impactos. Limito la probabilidad anterior para que las siguientes observaciones puedan modificar incluso un píxel que haya llegado a blanco o negro.

Al volver a la escala de 0 a 255, si el redondeo da `127`, guardo `128`. De esta forma puedo reservar el valor `127` para reconocer los píxeles que nunca se han observado.

### 3. Proyección de los rayos con `update_map()`

Calculo la separación angular entre rayos a partir de los ángulos mínimo y máximo del escaneo y del número de medidas recibidas. Para orientar cada rayo en el mapa, sumo la orientación del robot y resto los **90°** que corresponden al frente del láser.

```python
angulo = pose.yaw + laser.minAngle + i * paso - FRENTE_LASER

x1, y1 = a_mapa(
    pose.x + alcance * math.cos(angulo),
    pose.y + alcance * math.sin(angulo)
)
```

El alcance que utilizo es el menor entre **3,5 m** y el máximo del sensor. Recorro en píxeles el segmento desde el robot hasta el extremo calculado. Solo considero que hay impacto cuando la medida es finita y está por debajo de ese límite.

```python
ocupado = impacto and j == pasos
update_value(x, y, 0.3 if ocupado else 0.7)
```

Si hay impacto, el último píxel recibe evidencia de obstáculo y los anteriores reciben evidencia de espacio libre. Si la medida alcanza o supera el límite, todo el tramo recorrido recibe evidencia de espacio libre. Después de procesar el escaneo, muestro la imagen con `WebGUI.setUserMap(user_map)`.

### 4. Búsqueda del camino con `get_succesor()` y `get_path()`

Desde cada celda considero cuatro movimientos posibles. Cada uno desplaza el robot un paso en un solo eje.

```python
def get_succesor(celda):
    x, y = celda
    return [(x, y + 1), (x + 1, y), (x, y - 1), (x - 1, y)]
```

Antes de buscar un camino, selecciono los píxeles con valor inferior a `100`, que el planificador considera obstáculos. Después amplío su contorno mediante una dilatación con un elemento elíptico de **11 píxeles de radio**. Este margen permite tener en cuenta el espacio que ocupa el robot al pasar cerca de una pared.

```python
prohibido = cv2.dilate(
    (user_map < 100).astype(np.uint8),
    margen
)
```

Para encontrar el camino utilizo una **búsqueda en anchura (BFS)**. En la cola guardo cada celda junto con el camino que lleva hasta ella. Al evaluar un vecino, compruebo todos los píxeles del segmento entre ambas celdas. Esto permite detectar, por ejemplo, una pared que atraviese el segmento aunque sus dos extremos estén libres.

Descarto los movimientos que salen del mapa, atraviesan un obstáculo, entran en su margen o ya están bloqueados. Si la celda inicial está dentro del margen, permito que el primer movimiento salga de él, siempre que el resto del segmento quede despejado y que en ningún punto atraviese una pared.

```python
if user_map[y1, x1] == DESCONOCIDA and vecino not in visitadas:
    return nuevo_camino

if np.all(user_map[ys, xs] > DESCONOCIDA):
    explored.add(vecino)
    frontier.append((vecino, nuevo_camino))
```

La primera condición identifica un **objetivo de exploración**. Si el movimiento es admisible y termina en un píxel gris cuya celda todavía no he visitado, devuelvo el camino. La segunda condición permite utilizar un vecino como **paso intermedio**. En ese caso exijo que todo el segmento sea conocido y libre para continuar la búsqueda desde él.

### 5. Comprobación del frente con `distancia_frontal()`

Antes de avanzar compruebo qué hay en la dirección de movimiento. Para ello expreso el ángulo de cada rayo respecto al frente y selecciono las distancias positivas que quedan dentro de un sector de **30° a cada lado**.

```python
angulo = normalizar(
    laser.minAngle + i * paso - FRENTE_LASER
)

if abs(angulo) <= math.radians(30) and dist > 0:
    distancias.append(dist)
```

Devuelvo la menor distancia del sector. Así puedo detectar un obstáculo ligeramente desplazado a un lado aunque el rayo central tenga espacio libre. Si no hay medidas válidas en el sector, la función devuelve `None` y el robot espera detenido.

## Funcionamiento

### 1. Actualización del mapa y elección del objetivo

Al inicio de cada ciclo leo la pose y el láser. Cuando el robot está sin objetivo, lo detengo con `parar()`, actualizo el mapa y busco un camino desde la última celda alcanzada.

```python
parar()
update_map(laser, pose)
camino = get_path(actual)
```

Si encuentro un camino, selecciono **solo su primera celda** mediante `objetivo = camino[0]`. Por ejemplo, aunque la zona gris esté a tres pasos, el robot ejecuta el primero y vuelve a planificar desde allí. Si desde esa nueva posición ya puede ver la zona que antes era gris, la siguiente búsqueda tendrá en cuenta esa información.

### 2. Orientación y desplazamiento hasta la celda

Calculo la distancia al objetivo y el error entre la dirección deseada y la orientación actual. Normalizo el error angular para que el robot tome el sentido de giro más corto.

```python
distancia = math.hypot(x - pose.x, y - pose.y)
error = normalizar(math.atan2(y - pose.y, x - pose.x) - pose.yaw)
```

Si el error supera **0,08 rad** en valor absoluto, el robot gira sobre sí mismo con una velocidad angular limitada a **1 rad/s** en cada sentido. Cuando está orientado y tiene espacio por delante, empieza a avanzar.

```python
HAL.setV(min(0.30, 3 * distancia))
HAL.setW(error)
```

La velocidad lineal alcanza un máximo de **0,30 m/s** y disminuye al acercarse. Durante el avance mantengo una corrección angular para seguir apuntando hacia la celda. Cuando faltan menos de **5 cm**, detengo el robot, guardo la celda en `visitadas` y dejo el objetivo en `None` para iniciar la siguiente búsqueda.

### 3. Reacción ante un obstáculo

Aunque el planificador haya aceptado el tramo, sigo comprobando el láser antes de avanzar. Si el obstáculo frontal más cercano está a menos de **0,55 m**, detengo el robot y bloqueo ese movimiento.

```python
bloqueados.add((actual, objetivo))
objetivo = actual
regresando = True
```

Guardo el bloqueo en el sentido que acabo de intentar. Por ejemplo, si encuentro un obstáculo al ir de `(0, 0)` a `(1, 0)`, la próxima búsqueda evitará ese paso desde `(0, 0)`.

A continuación utilizo como objetivo la última celda alcanzada. Para regresar, el robot se orienta hacia ella y avanza con el mismo controlador. Si llega, vuelve a buscar un camino. Si también encuentra un obstáculo al intentar regresar, se detiene y termina la ejecución.

### 4. Fin de la exploración

Cuando la cola de BFS se vacía sin encontrar un objetivo, `get_path()` devuelve `None` y finalizo el bucle.

```python
if not camino:
    print("Fin: no hay objetivos grises accesibles.")
    break
```

En ese momento ya no encuentro un objetivo gris accesible desde la celda actual con los movimientos y el margen permitidos. Todavía pueden quedar zonas grises, por ejemplo al otro lado de un paso demasiado estrecho para el robot.

## Conclusión

En esta práctica he combinado la construcción de un **mapa de ocupación** con una **búsqueda en anchura** para decidir el siguiente movimiento del robot. Las lecturas del láser permiten distinguir el espacio recorrido por cada rayo del punto donde aparece una pared. El planificador utiliza esa información para acercarse a una zona pendiente de explorar.

He utilizado dos escalas distintas. El láser actualiza el mapa hasta **3,5 m** de distancia y el robot avanza en **pasos de 30 cm**. Así puedo aprovechar una pared detectada a varios metros para planificar el recorrido y revisar esa decisión después de cada desplazamiento.

## Vídeo de demostración

<!-- Añade aquí el enlace al vídeo de esta práctica. -->
