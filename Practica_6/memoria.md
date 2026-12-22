# Localización Monte Carlo mediante láser

## Objetivo

El objetivo de esta práctica es estimar la **posición y la orientación del robot dentro de un mapa conocido**. Para ello utilizo un filtro de partículas, donde cada partícula representa una posible posición `(x, y)` y orientación `yaw` del robot.

Para determinar qué partículas representan mejor la pose del robot, comparo dos medidas de distancia:

- **Distancia real**, obtenida mediante el sensor láser del robot.
- **Distancia simulada**, calculada sobre el mapa desde la posición y orientación de cada partícula.

Si el robot detecta una pared a un metro por delante, tendrán más peso las partículas que también tengan una pared a esa distancia en su dirección de avance. Repito esta comparación en varias direcciones para tener en cuenta la forma del entorno.

## Componentes

Para esta práctica utilizo los siguientes componentes:

- **Sensor láser.** Proporciona 180 medidas de distancia distribuidas por la parte delantera del robot, con una resolución de un grado.
- **Mapa del entorno.** Utilizo `mapgrannyannie.png` para consultar qué celdas están libres y simular las distancias que mediría el láser desde cada partícula.
- **Sistema de posicionamiento.** Mediante `HAL.getPose3d()` obtengo el desplazamiento del robot entre dos iteraciones. También utilizo su posición como referencia para comprobar la estimación.
- **Sistema de movimiento.** Controlo la velocidad lineal con `HAL.setV()` y la velocidad angular con `HAL.setW()`.
- **Interfaz de visualización.** Mediante `WebGUI` represento la nube de partículas y la pose estimada sobre el mapa.

La implementación está realizada en **Python**. Utilizo `math` para los cálculos de distancias y ángulos, y `random` para distribuir y remuestrear las partículas.

## Métodos auxiliares

### 1. Inicialización de las partículas con `establish_init_particles()`

Al comenzar la práctica genero **250 partículas** repartidas aleatoriamente por el mapa. Para crear cada partícula, elijo una fila y una columna y las convierto a coordenadas del mundo mediante `WebGUI.mapToPose()`.

```python
fila = random.randrange(alto)
columna = random.randrange(ancho)
pose = WebGUI.mapToPose(fila, columna, 0)
```

Después asigno una orientación aleatoria entre `0` y `2π` radianes y un peso inicial de `1`.

```python
angulo = random.uniform(0, math.tau)
particles.append([pose[0], pose[1], angulo, 1])
```

Cada partícula queda representada mediante cuatro valores: `[x, y, orientación, peso]`. En este primer reparto se puede elegir cualquier celda del mapa. Las partículas que caen dentro de una pared se descartan posteriormente al simular el láser.

### 2. Procesamiento del láser con `parse_laser_data()` y `get_min()`

El láser numera sus rayos empezando por la derecha del robot. Para expresar cada ángulo respecto a la dirección frontal, resto 90 al índice de la medida y convierto el resultado a radianes.

```python
dist = laser_data.values[i]
angle = math.radians(i - 90)
```

De esta forma, el índice `0` corresponde a **−90°**, el `90` corresponde al **frente** y el `179` corresponde a **+89°**.

La función devuelve las medidas en coordenadas polares y cartesianas. Para el movimiento utilizo la lista polar y selecciono con `get_min()` la distancia al obstáculo más cercano. Para calcular los pesos de las partículas utilizo directamente las distancias de `laser_data.values`.

### 3. Actualización del movimiento con `mover_particulas()`

Para desplazar las partículas calculo cuánto se ha movido y girado el robot desde la iteración anterior.

```python
dx = x - anterior[0]
dy = y - anterior[1]
dyaw = yaw - anterior[2]
```

Después sumo esos incrementos a cada partícula.

```python
for particle in particles:
    particle[0] = particle[0] + dx
    particle[1] = particle[1] + dy
    particle[2] = particle[2] + dyaw
```

En esta implementación, `dx` y `dy` están expresados en los ejes globales del mapa. Por tanto, todas las partículas reciben el mismo desplazamiento, incluso cuando tienen orientaciones distintas.

Para comprobar si una partícula sigue dentro del mapa, utilizo `esta_dentro_del_mapa()`. Esta función convierte su posición a píxeles con `WebGUI.poseToMap()` y comprueba que la fila y la columna estén dentro de los límites de la imagen.

### 4. Simulación del láser con `simular_rayo()`

Para saber qué distancia mediría una partícula en una dirección determinada, simulo un rayo que parte de su posición `(x, y)`. El rayo avanza en pasos de **0,05 m** y en cada paso calculo el punto alcanzado.

```python
rx = x + distancia * coseno
ry = y + distancia * seno
pixel = WebGUI.poseToMap(rx, ry, 0)
```

Convierto ese punto a una fila y una columna para comprobar si el rayo ha llegado a un obstáculo. En el mapa considero ocupadas las celdas cuyo canal verde tiene un valor menor o igual que `0.95`.

El resultado depende de dónde termina el rayo:

- Si encuentra un obstáculo o sale del mapa, devuelve la distancia recorrida.
- Si el impacto se produce en el punto de partida, devuelve `None` y descarto la partícula.
- Si alcanza los **3,5 m** sin encontrar un obstáculo, devuelve `3.5`.

### 5. Cálculo del peso con `calcular_pesos()`

Comparar los 180 rayos para cada una de las 250 partículas supondría simular hasta 45 000 rayos por iteración. Para reducir este cálculo, selecciono **una medida de cada nueve**, de modo que utilizo **20 direcciones por partícula**.

```python
for i in range(0, 180, 9):
    real = laser[i]
    distancia_real = min(real, alcance) if real >= 0 else None
    mediciones.append((math.radians(i - 90), distancia_real))
```

Limito las distancias reales al mismo alcance de **3,5 m** utilizado en la simulación. Para orientar cada rayo sobre el mapa, sumo el ángulo de la medida a la orientación de la partícula.

```python
distancia = simular_rayo(x, y, orientacion + angulo_relativo, alcance)
```

Después calculo la diferencia absoluta entre la distancia real y la simulada. A partir del error medio de las medidas válidas, obtengo el peso de la partícula.

```python
error_medio = error / cantidad_mediciones
particula[3] = max(0.0, 1 - error_medio / alcance)
```

Si todas las distancias coinciden, el error medio es cero y la partícula recibe un **peso de 1**. Cuanto mayor sea la diferencia entre ambos escaneos, menor será su peso.

### 6. Estimación de la pose con `estimar_posicion()`

Para obtener una única pose a partir de la nube, selecciono el **10 % de las partículas válidas con mayor peso**. Si varias empatan con el peso de corte, las incluyo también.

Calculo la posición estimada haciendo la media de las coordenadas del grupo seleccionado.

```python
x = sum(p[0] for p in mejores) / total
y = sum(p[1] for p in mejores) / total
```

Para la orientación utilizo la **media circular**. Por ejemplo, dos partículas orientadas a `179°` y `−179°` apuntan prácticamente en la misma dirección, aunque la media aritmética de ambos ángulos dé `0°`. Para tener en cuenta ese salto, sumo por separado los senos y los cosenos.

```python
seno = sum(math.sin(p[2]) for p in mejores)
coseno = sum(math.cos(p[2]) for p in mejores)
```

Obtengo el ángulo con `math.atan2(seno, coseno)`. Si las orientaciones se compensan y la dirección resultante es prácticamente nula, utilizo la orientación de una de las partículas de mayor peso.

### 7. Remuestreo de las partículas con `fusion()`

Una vez calculados los pesos, genero una nueva población de **250 partículas**. Para ello utilizo `random.choices()`, que permite seleccionar varias veces la misma partícula.

```python
elegidas = random.choices(particles, weights=pesos, k=CANTIDAD_PARTICULAS)
```

Las partículas cuyo láser simulado se parece más al real tienen mayor probabilidad de aparecer en la siguiente iteración. Para que las copias puedan explorar posiciones próximas, añado una pequeña variación aleatoria.

```python
x = x_original + random.uniform(-0.05, 0.05)
y = y_original + random.uniform(-0.05, 0.05)
yaw = yaw_original + random.uniform(-0.1, 0.1)
```

La variación máxima es de **5 cm por eje** y **0,1 radianes en la orientación**. Si la nueva posición queda fuera del mapa, recupero las coordenadas `(x, y)` originales. Si cae dentro de una pared, se detectará en la siguiente evaluación del láser. Cada copia empieza la siguiente iteración con peso `1`.

## Funcionamiento

### 1. Lectura del láser y movimiento del robot

Para el movimiento del robot **he utilizado el mismo comportamiento que en la Práctica 1**. Mantengo la máquina de estados con avance (`FORWARD`), retroceso (`BACK`), giro (`TURN`) y espiral (`SPIN`). La distancia al obstáculo más cercano permite decidir cuándo iniciar una maniobra de retroceso.

El bucle comienza leyendo el láser con `HAL.getLaserData()`. Si todavía no hay 180 medidas disponibles, detengo el robot hasta recibir un escaneo completo.

### 2. Desplazamiento y evaluación de las partículas

Después de actualizar el movimiento del robot, desplazo las partículas, elimino las que han salido del mapa y calculo el peso de las restantes con el escaneo actual.

```python
anterior = mover_particulas(particles, anterior)
particles = [p for p in particles if esta_dentro_del_mapa(p[0], p[1])]
validas = calcular_pesos(particles, laser_data.values)
```

### 3. Visualización de la pose estimada

Si quedan partículas válidas, calculo la pose estimada y la represento en la interfaz.

```python
x, y, yaw = estimar_posicion(validas)
WebGUI.showPosition(x, y, yaw)
```

También muestro la nube de partículas antes del remuestreo con `WebGUI.showParticles()` e imprimo en la terminal la **posición estimada** junto a la **posición del robot en el simulador**. Así puedo comparar ambas durante el recorrido y observar en el mapa si las partículas se concentran en una zona o siguen repartidas entre varias.

### 4. Preparación de la siguiente iteración

Al final del ciclo remuestreo las partículas válidas. Si todas tienen peso cero, la selección se realiza con la misma probabilidad para cada una. Si se han descartado todas, vuelvo a generar la población inicial.

```python
particles = fusion(validas) if validas else establish_init_particles()
```

## Conclusión

En esta práctica he implementado un sistema de **localización Monte Carlo** que combina el desplazamiento del robot con las distancias de un sensor láser. El desplazamiento actualiza las posibles poses y la comparación con el mapa permite valorar cuáles explican mejor lo que observa el robot.

He utilizado **250 partículas y 20 rayos por partícula** para limitar el número de simulaciones en cada iteración. Para interpretar el resultado también es importante observar la nube completa. Si dos zonas del mapa tienen una distribución de paredes parecida, ambas pueden recibir pesos altos y la posición media puede quedar entre ellas.

## Vídeo de demostración

[Screencast from 2026-12-22 19-46-21.webm](https://github.com/user-attachments/assets/343840ed-36f6-4828-9261-11c3ec4da33b)

