# Validación de cuatro vehículos — 3 de diciembre de 2026

Ejecuciones reales en ROS 2 Humble, con cuatro agentes en una misma instancia del motor F1TENTH Gym fijado por el proyecto, RViz y DDS. Se utilizó el mapa original en pista libre y el mapa derivado con cinco obstáculos de ocupación en la otra prueba. Los dos modos se reproducen con la [guía de flota](FLOTA.md).

| Ambiente | Vehículo | Vueltas reales | Mejor de las primeras diez | Colisiones registradas | Scans guardados / recibidos |
|---|---|---:|---:|---:|---:|
| Pista libre | `car1` | 10 | 125.58 s | 0 | 125463 / 125463 |
| Pista libre | `car2` | 10 | 125.53 s | 0 | 125344 / 125344 |
| Pista libre | `car3` | 10 | 125.50 s | 0 | 125274 / 125274 |
| Pista libre | `car4` | 10 | 125.48 s | 0 | 125170 / 125170 |
| Cinco obstáculos | `car1` | 10 | 115.13 s | 0 | 115604 / 115604 |
| Cinco obstáculos | `car2` | 10 | 115.20 s | 0 | 115562 / 115562 |
| Cinco obstáculos | `car3` | 10 | 115.20 s | 0 | 115513 / 115513 |
| Cinco obstáculos | `car4` | 10 | 115.18 s | 0 | 115472 / 115472 |

Los tiempos proceden de `/clock` en modo **lockstep**. Cada coche tiene su propia puerta de salida; se conservan todas las vueltas adicionales hasta que los cuatro completan el objetivo. El video mantiene el tiempo real de captura, sin cortes ni cambios de velocidad.

| Ambiente | Controles de recorrido | Controles de datos | Parada conjunta medida |
|---|---:|---:|---:|
| Pista libre | 81/81 | 90/90 | 3.99 s |
| Cinco obstáculos | 82/82 | 90/90 | 3.99 s |

El observador registró 4,00 s de parada en ambos ambientes. El reconteo con las odometrías sincronizadas midió 3,99 s, dentro de la tolerancia de 0,05 s declarada por el auditor.

Cada vuelta real atravesó cinco sectores ordenados de la pista. Se comprobaron los centros dentro del carril, las banderas de colisión de los cuatro cuerpos, los límites de comandos y la parada final. La auditoría de datos incluye timestamps, frames, contadores de mensajes, retornos LiDAR y coincidencia de los CSV con la odometría. Los CSV son una vista reducida; el rosbag guarda cada scan y odometría recibidos.

- [Informes de pista libre](evidence/fleet_20261203/free/checks.json), [resumen](evidence/fleet_20261203/free/summary.json), [configuración](evidence/fleet_20261203/free/fleet.yaml) y [verificación del video](evidence/fleet_20261203/free/video_qa.json).
- [Informes con obstáculos](evidence/fleet_20261203/obstacles/checks.json), [resumen](evidence/fleet_20261203/obstacles/summary.json), [configuración](evidence/fleet_20261203/obstacles/fleet.yaml) y [verificación del video](evidence/fleet_20261203/obstacles/video_qa.json).

Las pruebas automatizadas aprobaron **27/27** y las comprobaciones del entorno **45/45**. Las seis fuentes fijadas del motor conservan sus hashes y no se cambiaron el paso físico, el integrador ni los parámetros de los vehículos. Las fuentes del puente/control y los auditores utilizados se identifican en los manifiestos e informes.

Las carpetas de evidencia contienen informes pequeños y CSV de vueltas. Los rosbags completos, las telemetrías y las grabaciones se conservan en las carpetas locales de cada ejecución; no se incluyen los archivos grandes en Git. Para generar tus propias evidencias ejecuta los comandos de la guía.

Alcance: se comprueban los mensajes recibidos por el observador DDS. El reconteo utiliza el mismo algoritmo de puerta con otra lectura de la odometría y el mismo reloj simulado; la comprobación geométrica evalúa los centros de los coches. No se exige un adelantamiento para esta prueba de circulación de cuatro vehículos.

## Estelas temporales y cuatro consolas

La actualización de la presentación se comprobó con **una vuelta completa por coche en cada ambiente**, usando ROS 2 Humble nativo, cuatro agentes físicos, sus LiDAR y capturas directas de RViz junto a cuatro terminales reales. Estas pruebas cortas se mantienen separadas de las tandas de diez vueltas de la tabla anterior. No se modificaron las políticas ni sus límites de velocidad.

| Ambiente | Vueltas de cada coche | Colisiones | Controles de recorrido y eventos | Controles de datos | Adelantamientos confirmados |
|---|---:|---:|---:|---:|---:|
| Pista libre | 1 | 0 | 84/84 | 90/90 | 0 |
| Cinco obstáculos | 1 | 0 | 85/85 | 90/90 | 0 |

- [Auditoría de pista libre](evidence/fleet_view_20261203/free/checks_fleet.json) y [resumen](evidence/fleet_view_20261203/free/summary_fleet.json).
- [Auditoría con obstáculos](evidence/fleet_view_20261203/obstacles/checks_fleet.json) y [resumen](evidence/fleet_view_20261203/obstacles/summary_fleet.json).
- [Índice de evidencia de la interfaz](evidence/fleet_view_20261203/index.json): manifiestos, configuración, CSV de vueltas, cuatro logs individuales y comprobación de decodificación completa de cada captura.

Las **33 pruebas automatizadas** y las **45 comprobaciones del entorno** pasan. Para comprobar también la detección positiva, el nuevo observador releyó las 250.511 odometrías recibidas de la tanda anterior de **dos coches**, del 26 de noviembre: recuperó sus cuatro adelantamientos en 19,53; 395,67; 772,41 y 1149,39 s. El [informe de reproducción](evidence/fleet_view_20261203/previous_two_car_replay.json) identifica la fuente y el hash del observador. Es una comprobación con evidencia anterior, no cuatro adelantamientos nuevos de la flota.

Consulta la [guía de la vista y los criterios del adelantamiento](FLOTA.md#cómo-se-mide-un-adelantamiento). Las estelas solo conservan los últimos 12 segundos simulados en pantalla; los datos originales permanecen en el rosbag.

Consolas de la prueba en pista libre: [car1](evidence/fleet_view_20261203/free/car1.txt), [car2](evidence/fleet_view_20261203/free/car2.txt), [car3](evidence/fleet_view_20261203/free/car3.txt), [car4](evidence/fleet_view_20261203/free/car4.txt).

Consolas de la prueba con obstáculos: [car1](evidence/fleet_view_20261203/obstacles/car1.txt), [car2](evidence/fleet_view_20261203/obstacles/car2.txt), [car3](evidence/fleet_view_20261203/obstacles/car3.txt), [car4](evidence/fleet_view_20261203/obstacles/car4.txt).
