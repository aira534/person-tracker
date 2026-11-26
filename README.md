# person-tracker
El objetivo de este paquete es seguir a una persona cuando sale del campo de visión de la cámara y reconocerla cuando vuelve a entrar.

*English version: [README_en.md](README_en.md)*

Proyecto desarrollado en un ordenador con una unidad de procesamiento gráfico *(GPU) NVIDIA RTX 4060*, con la cámara `oak_d_camera` de *Luxonis* y el LiDAR *RPLIDAR*.

## Funcionamiento
El sistema combina la cámara y el LiDAR mediante varios nodos:
- **DetectionTo3DfromDepthNode:** recibe las detecciones de YOLO, las pasa a 3D con la imagen de profundidad y las transforma a `odom`. Publica en `/detections_3d_odom`.
- **ObjectProcessingNode:** segmenta el scan del LiDAR en objetos y publica sus centros en `odom` en `/lidar_objects`.
- **PersonTrackerNode:** fusiona ambas fuentes. Solo la cámara crea entidades (personas) y el LiDAR las actualiza, también fuera del campo de visión de la cámara, prediciendo su posición con la velocidad. Publica en `/tracked_entities`.
- **TrackerDebugNode:** publica los marcadores para RViz en `/debug/tracked_entities_markers`.
- He creado un paquete de interfaces que contiene un tipo de mensaje específico para las entidades detectadas y publicadas.

**COMANDOS**
Activar `debug` para visualizar las entidades en RViz.
```bash
ros2 launch person_tracker person_tracker.launch.py debug:=true
```

## Ramas
- **cambios-viejos:** copia de seguridad de mi enfoque original, en el que el LiDAR creaba una entidad por cada objeto detectado.
- **main:** contiene la versión actual, que explico a continuación.

## Troubleshooting
### Problema de enfoque
En mi enfoque original (rama `cambios-viejos`) los nodos estaban conectados así:
- **ObjectProcessingNode:** segmentaba el scan del LiDAR y publicaba los centros de los objetos en `/lidar_objects`.
- **LidarTrackerNode:** seguía todos los objetos del LiDAR. Creaba una entidad nueva por cada centro que no estuviera asociado, la asociaba en los siguientes scans con el punto más cercano (a menos de 0.6 m), predecía su posición con la velocidad y la borraba tras `max_misses` scans sin verla. Publicaba las entidades en `/tracked_entities`.
- **DetectionTo3DfromDepthNode:** pasaba las detecciones de YOLO a 3D en `odom` y las publicaba en `/detections_3d_odom`.
- **PersonTrackerNode (`sensor_fusion`):** la idea era sincronizar `/tracked_entities` y `/detections_3d_odom` con `message_filters` (`ApproximateTime`) y decidir qué entidad del LiDAR era cada persona detectada por YOLO. Este nodo no llegué a implementarlo.

Al probarlo me di cuenta de que este enfoque era inviable. El LiDAR detecta también paredes, patas de sillas, columnas o piernas separadas, y en los bags daba entre 20 y 30 objetos por scan. Como el LiDAR creaba una entidad por cada uno, había tantas entidades trackeándose a la vez, muchas de ellas muy cerca unas de otras, que al asociar por cercanía los IDs se intercambiaban todo el rato, y además aparecían puntos fantasma. Con IDs del LiDAR que cambiaban constantemente, el nodo de fusión no podía saber qué entidad era cada persona, así que no tenía sentido emparejarlas después.

Para solucionarlo cambié la arquitectura: ahora solo la cámara crea entidades, ya que solo YOLO sabe que algo es una persona, y el LiDAR únicamente actualiza las entidades que ya existen. Los objetos del LiDAR que no se asocian a ninguna entidad se ignoran.

## Otros cambios
Además del cambio de arquitectura, realicé los siguientes cambios respecto a mi enfoque original. Algunos los justifiqué midiendo con los bags de `bags/corrected_bags` y otros razonando a partir de problemas que observé en ellos.

- **Asociación greedy global:** antes cada entidad, por orden, cogía el punto libre más cercano, por lo que la primera de la lista podía "robarle" el punto a otra. Creé la función `associate_closest`, que calcula todas las parejas entidad–punto a menos del margen, las ordena de más cerca a más lejos y las asigna sin repetir. La usan el LiDAR (margen de 0.6 m) y la cámara (1.0 m).
- **La cámara mantiene viva una entidad que el LiDAR ha perdido:** si la cámara ve a una persona cuya entidad tiene `misses > 0`, le asigna la posición de la cámara y pone `misses = 0`. Si no, alguien que la cámara ve pero el LiDAR no (lejos, pegado a otro objeto o tapado por otra persona) se borraba tras `max_misses` scans.

  Pensé esto porque me di cuenta de que el láser solo detecta las piernas (está a una altura muy baja) y en mis bags, o al menos los de las pruebas sin el robot, ocurrían oclusiones por sillas por ejemplo (de mitad de cuerpo). Entonces no tenía sentido que las personas se perdieran cuando el laser las pierde, ya que siguen siendo trackeadas con la cámara, que es más seguro que volver a predecir su posición.

  Para comprobar si esta regla hacía falta, pasé los 9 bags con y sin ella (una ejecución por versión). Sin la regla salieron muchísimos más IDs que con ella: 67 IDs en total sin la regla frente a 38 con ella.

  Sin regla: **[pruebas/regla_camara/sin_regla_1run.txt](pruebas/regla_camara/sin_regla_1run.txt)**

  Con regla: **[pruebas/regla_camara/con_regla_1run.txt](pruebas/regla_camara/con_regla_1run.txt)**


- **Velocidad solo entre posiciones del LiDAR:** añadí el campo `position_from_lidar` para calcular la velocidad solo entre dos posiciones del LiDAR. Restar una posición de la cámara y otra del LiDAR produce picos falsos, porque cada sensor tiene su propio error.
- **Filtro de velocidad:** añadí una media móvil exponencial `v = velocity_alpha·v_medida + (1 − velocity_alpha)·v_anterior`, con `velocity_alpha = 0.3` en `config/params.yaml`, que se fía un 30 % de la velocidad nueva y un 70 % de la anterior. Lo hice así porque la velocidad calculada directamente entre dos posiciones del LiDAR tenía a veces picos muy grandes, por ejemplo por el parpadeo de algunos centroides, y con ellos la predicción se iba lejos de la persona y se cambiaba el ID.

  Para comprobar si el filtro hacía falta, pasé los 9 bags con y sin él (con `velocity_alpha = 1.0`, que equivale a no filtrar), una ejecución por versión. Sin el filtro salieron 49 IDs frente a 38 con él, y ningún bag mejoró sin él.

  Sin media: **[pruebas/media_velocidad/sin_media_1run.txt](pruebas/media_velocidad/sin_media_1run.txt)**

  Con media: **[pruebas/media_velocidad/con_media_1run.txt](pruebas/media_velocidad/con_media_1run.txt)**

- **Predicción durante las oclusiones:** antes solo predecía si la entidad se había visto en el scan anterior (`misses == 0`) y durante menos de 0.4 s, y al perderla ponía la velocidad a 0. Lo había hecho así para evitar los saltos de velocidad, pero los resolví de otra forma con la media móvil exponencial (ver el filtro de velocidad). Además, conceptualmente no tenía sentido para mi enfoque, ya que la idea es predecir justo cuando no se ve a la persona. Ahora predigo mientras la entidad exista (`dt > 0`), el límite lo marca `max_misses`, y la velocidad ya no se pone a 0.
- **Límite de profundidad:** en `DetectionTo3DfromDepthNode`, además de valores no válidos, ahora descarto las profundidades de 0, que indican un píxel sin dato, y pongo un límite a la profundidad máxima. De momento elegí 8 m porque los bags están grabados en una habitación, pero se puede modificar según el escenario con el parámetro `max_depth`. Lo puse para que un fallo puntual de la profundidad de la cámara no genere detecciones a 30 m o más. En las pruebas realizadas podemos observar una mejora importante si introducimos el límite: 56 IDs sin el límite frente a 38 con él.

  Sin límite: **[pruebas/limite_profundidad/sin_lim_1run.txt](pruebas/limite_profundidad/sin_lim_1run.txt)**

  Con límite: **[pruebas/limite_profundidad/con_lim_1run.txt](pruebas/limite_profundidad/con_lim_1run.txt)**

## Observaciones
- **La cámara y el LiDAR llegan en momentos distintos:** por eso no sincronizo los dos sensores en el tracker, ya que al esperar a tener un mensaje de cada uno las posiciones estarían desactualizadas. Cada sensor actualiza las entidades en cuanto llega su mensaje. Mi hipótesis es que las detecciones de la cámara llegan más tarde por el procesamiento de YOLO y de la profundidad.
- **Variación entre ejecuciones:** los resultados cambian de una ejecución a otra probablemente porque el tiempo de procesamiento de YOLO no es siempre el mismo. Para comparar versiones hay que repetir cada bag varias veces.

## Parámetros
- **max_dist:** es la distancia máxima entre dos puntos consecutivos del scan para considerarlos el mismo objeto. De momento tengo puesto 0.3 porque mostraba mejores resultados respecto a mayores distancias porque los objetos se funden unos con otros.
- **max_misses:** es el número de scans seguidos sin ver una entidad tras los que se borra. Lo tengo en 8 (unos 0,7 s con el LiDAR a ~11,6 Hz). Es un poco bajo de momento, pero con valores más altos la entidad vive más tiempo sin ver a la persona y su predicción puede engancharse a un objeto fijo.
- **min_obj_size y max_obj_size:** son el ancho mínimo y máximo, en metros, que tiene que tener un objeto del scan para publicarse en `/lidar_objects`. Los más pequeños se descartan como ruido y los más grandes como paredes u objetos que no pueden ser una persona.
- **velocity_alpha:** es el peso de la velocidad nueva en el filtro de velocidad.
- **max_depth:** es la profundidad máxima, en metros, de una detección de la cámara. Las detecciones más lejanas se descartan.

## Metodología
He utilizado varios scripts en [scripts/eval](/scripts/eval) para evaluar el tracker con los bags:
- **[run_bags.sh](/scripts/eval/run_bags.sh):** lanza YOLO y el tracker con cada bag, graba los topics y al terminar muestra una tabla con el número total de IDs de cada bag frente al número real de personas. Usa `ROS_DOMAIN_ID=77` para no interferir con otros procesos.

  **Ejemplos:** requiere `yolo_ros` y `perception-study` (por el archivo `mod_botsort.yaml`) en el mismo workspace.

  - **Uso sin guardar la grabación** (solo en directorio temporal):
    ```bash
    D=$(mktemp -d)
    [WS=<your_workspace>] [BAGS_DIR=<your_bags>] src/person_tracker/scripts/eval/run_bags.sh $D | tee tabla.txt
    ```

  - **Uso guardando grabación para posterior análisis con *ids.py*:**
    ```bash
    [WS=<your_workspace>] [BAGS_DIR=<your_bags>] src/person_tracker/scripts/eval/run_bags.sh <carpeta> | tee tabla.txt
    ```

- **[ids.py](/scripts/eval/ids.py):** muestra cuándo y dónde nace y muere cada ID, y en qué porcentaje de scans lo vio el LiDAR.

## Limitaciones conocidas
- **Pérdida por ambos sensores:** si la cámara y el LiDAR pierden a la persona, al volver recibe un ID nuevo.
- **Cruces fuera de la cámara:** si la persona seguida pasa junto a otra persona quieta, o a un objeto fijo, fuera del campo de visión de la cámara, el ID puede saltar a ese otro objeto (bag `cruzar`).
- **Fantasmas:** un error de profundidad puntual puede crear un ID que desaparece enseguida.

## Resultados
Este es el fichero con la media de IDs detectados en cada bag en 5 pasadas con el script de evaluación: [resultados/resumen.txt](resultados/resumen.txt)

Y aquí una tabla visual del contenido de este fichero resumen:

| bag | personas (IDs ideales) | media | mín | máx |
|---|---|---|---|---|
| cruzar | 1 | 3.2 | 3 | 4 |
| duo_normal_mov | 2 | 2.6 | 2 | 3 |
| duo_partial_oclusion | 2 | 2.8 | 2 | 4 |
| duo_reid | 2 | 4.0 | 3 | 5 |
| duo_reid_cruzar | 2 | 7.6 | 7 | 8 |
| one_normal_mov | 1 | 1.0 | 1 | 1 |
| one_reid | 1 | 1.8 | 1 | 3 |
| trio_normal_mov | 3 | 8.4 | 7 | 10 |
| trio_partial_oclusion | 3 | 6.8 | 6 | 9 |
| **Total** | **17** | **38.2** | | |
