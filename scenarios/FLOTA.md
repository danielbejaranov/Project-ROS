# Cuatro vehículos en Sakhir

Este modo ejecuta **cuatro agentes físicos en la misma instancia de F1TENTH Gym**, conectados a ROS 2 Humble. Cada coche tiene su propio LiDAR, odometría, comandos, bandera de colisión, política reactiva, contador y cronómetro. RViz muestra los cuatro modelos con colores y etiquetas diferentes, sus trayectorias medidas y una consola real de ejecución.

Consulta los [resultados y las auditorías de diez vueltas por vehículo en ambos ambientes](RESULTADOS_FLOTA.md).

## Preparación

Completa la [instalación del proyecto](../README.md) y la [generación del mapa con cinco obstáculos](README.md#1-cinco-obstáculos-estáticos). Se utilizan los archivos locales `results/Sakhir_map.yaml/.png` y `results/Sakhir_obstacles_5.yaml/.png`. El segundo mapa contiene obstáculos de ocupación reales, detectables por el LiDAR y el motor de colisiones.

Desde la raíz del clon:

```bash
./start_ros2.sh check
./start_ros2.sh exec python3 -m pytest -q tests
```

Las pruebas deben mostrar **27 passed**. El instalador del proyecto incluye Xvfb, RViz, FFmpeg y xterm. Reserva unos **10 GB libres** para conservar ambas tandas con sus rosbags y videos. Cada ejecución necesita una pantalla virtual y un dominio ROS libres. Los comandos siguientes utilizan valores diferentes para permitir ambas pruebas simultáneamente si el equipo tiene recursos suficientes.

## Ambiente sin obstáculos añadidos

```bash
./start_ros2.sh exec python3 scenarios/run_fleet.py \
  --environment free \
  --out ros2_validation/mis_pruebas/flota_libre_01 \
  --display :210 --domain 210 --record-video
```

## Ambiente con cinco obstáculos

```bash
./start_ros2.sh exec python3 scenarios/run_fleet.py \
  --environment obstacles \
  --out ros2_validation/mis_pruebas/flota_obstaculos_01 \
  --display :211 --domain 211 --record-video
```

Cada comando termina automáticamente cuando los cuatro coches completan al menos diez vueltas y se verifica una parada conjunta de cuatro segundos simulados. Los coches que terminan antes siguen circulando hasta que todos alcanzan el objetivo; sus vueltas adicionales se conservan. La dirección sigue dependiendo del LiDAR durante el frenado. Una colisión registrada o un contador inválido detiene la prueba y no produce una validación aprobada.

El grabador captura las dos vistas de RViz y la consola en una pantalla virtual privada. Para abrir además una vista en tu escritorio mientras la tanda libre sigue activa, ejecuta desde otra terminal gráfica:

```bash
ROS_DOMAIN_ID=210 ./start_ros2.sh exec rviz2 \
  -d ros2_validation/mis_pruebas/flota_libre_01/fleet_overview.rviz \
  --ros-args -p use_sim_time:=true
```

Para observar la tanda con obstáculos, utiliza `ROS_DOMAIN_ID=211` y su archivo `flota_obstaculos_01/fleet_overview.rviz`. Esta ventana adicional recibe el mismo estado real; la captura original continúa en la pantalla privada.

Elige siempre una carpeta `--out` nueva. Ctrl+C cierra los procesos de esa ejecución y conserva el diagnóstico. El límite de pared predeterminado es de 3600 segundos; puede aumentarse con `--timeout-wall`. Para una demostración con avance de reloj normal añade `--mode wall`. El modo predeterminado, `lockstep`, espera un comando correspondiente al scan actual de **cada uno de los cuatro coches** antes de avanzar el siguiente paso físico de 0,01 s.

## Configuración y sensores

Los valores están en [fleet.yaml](fleet.yaml). Las salidas están separadas cinco metros sobre la recta inicial; el lanzador comprueba espacio libre para cada una. Cada coche cuenta vueltas completas desde su propia puerta de salida.

| Vehículo | Color | Salida `x, y` (m) | Tópicos principales |
|---|---|---|---|
| `car1` | Azul | `0.5, 15.0` | `/car1/scan`, `/car1/odom`, `/car1/drive` |
| `car2` | Naranja | `0.5, 10.0` | `/car2/scan`, `/car2/odom`, `/car2/drive` |
| `car3` | Verde | `0.5, 5.0` | `/car3/scan`, `/car3/odom`, `/car3/drive` |
| `car4` | Violeta | `0.5, 0.0` | `/car4/scan`, `/car4/odom`, `/car4/drive` |

También se publican `/<vehículo>/collision`, `status`, `timing_origin`, `path` y `robot_description`. Los frames `<vehículo>/base_link` y `<vehículo>/laser` son únicos; las posiciones se expresan en `map`. El reloj `/clock` es común. Las etiquetas y los cuatro contadores están en `/fleet/markers`.

Cada política recibe únicamente su propio scan para decidir dirección y velocidad. La odometría permite contar vueltas, registrar datos y coordinar el final. En pista libre se reutiliza `FastGapController`, con límite de 3,5 m/s; con obstáculos se utiliza `MidpointGapController`, con límite de 4,0 m/s. Los parámetros están separados por ambiente en el YAML. No se cambian el paso físico, el integrador ni los parámetros de los vehículos del motor fijado por el proyecto.

## Evidencia y reauditoría

Dentro de cada carpeta de ejecución encontrarás:

| Archivo | Contenido |
|---|---|
| `fleet.yaml`, `manifest.json` | Configuración aplicada, mapa, fuentes, modo y cierre de procesos |
| `run/rosbag/` | Todos los scans, odometrías y demás mensajes recibidos por el observador |
| `run/telemetry_car1.csv` … `telemetry_car4.csv` | Posición, velocidad medida y velocidad ordenada por coche |
| `run/laps_car1.csv` … `laps_car4.csv` | Todas las vueltas reales y sus tiempos |
| `run/summary_fleet.json` | Resultado conjunto y estado de cada coche |
| `checks_fleet.json` | Auditoría de recorrido y auditoría completa de datos incluida en `recording_audit` |
| `preflight.png` | Ventanas reales antes de empezar a circular |
| `evidencia_fleet_ros2_rviz.mp4` | Captura directa de RViz y consola si se pidió `--record-video` |

La auditoría automática relee el **rosbag cerrado**. Comprueba las vueltas de cada coche, cinco sectores ordenados por vuelta, centros dentro de la pista, límites de comandos, todas las banderas de colisión recibidas, parada final, cuatro vehículos sincronizados y coincidencia de mapas. La auditoría de datos comprueba tópicos, frames, timestamps, contadores de mensajes y correspondencia de los CSV con la odometría. El resultado exigido es `passed: true` y todos los controles aprobados.

Para repetir la auditoría, espera el cierre completo y usa un nombre de informe nuevo:

```bash
./start_ros2.sh exec python3 scenarios/validate_fleet.py \
  --run ros2_validation/mis_pruebas/flota_libre_01/run \
  --map-yaml results/Sakhir_map.yaml \
  --output ros2_validation/mis_pruebas/flota_libre_01/checks_repeticion.json
```

Para el otro ambiente, utiliza su carpeta y `--map-yaml results/Sakhir_obstacles_5.yaml`. Conserva completos `run/`, `fleet.yaml` y `manifest.json` si trasladas la evidencia a otra computadora.

Los tiempos de vuelta proceden de `/clock`; el video conserva el tiempo real de captura. Los CSV de telemetría son una vista reducida de la primera y cada décima odometría recibida; todos los scans se guardan por defecto en el rosbag. `--scan-stride N` permite un muestreo explícito y queda declarado en los informes. Las comprobaciones describen los mensajes recibidos por DDS y las banderas del motor; la geometría adicional evalúa los centros de los coches.

Para una prueba corta se puede añadir `--target-laps 1` y utilizar otra carpeta. Esto valida el arranque y una vuelta por coche; **no sustituye la validación de diez vueltas**.
