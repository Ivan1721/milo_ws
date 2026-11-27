# Parche de tf2_ros (deadlock de Humble)

**Problema:** en ROS 2 Humble (tf2_ros 0.25.23 y 0.25.24, la última a nov-2026) RViz se congela
cada tantos minutos. Es un deadlock en `tf2_ros::Buffer::waitForTransform`
(`src/tf2_ros/src/buffer.cpp`):

- hilo de RViz: toma `timer_to_request_map_mutex_` y, con él tomado, llama a
  `addTransformableRequest` (pide el lock de `tf2::BufferCore`);
- hilo del TransformListener: `setTransform` → `testTransformableRequests` tiene el lock de
  `BufferCore` y llama al callback, que pide `timer_to_request_map_mutex_`.

Lo dispara cualquier display de RViz que espere un TF (LaserScan, Polygon, ...). Se confirmó con
gdb el 17-11-2026 (backtraces en `~/rviz_trabado_*.txt`).

**Parche:** `addTransformableRequest` se llama SIN `timer_to_request_map_mutex_`; si el callback
llega antes de que el handle quede guardado, el resultado se guarda aparte y `waitForTransform`
lo usa. Sin miembros nuevos (no cambia el ABI de `tf2_ros::Buffer`). Buscar `PARCHE MILO` en
`src/tf2_ros/src/buffer.cpp`. Fuente: github.com/ros2/geometry2, rama humble, commit 404b722.

**Quién lo usa:** TODOS los nodos lanzados con `./robot.sh` (función `ros()` antepone
`parches/install/tf2_ros/lib` a `LD_LIBRARY_PATH`). El 17-11-2026 el mismo deadlock también
congeló el listener de TF de AMCL (dejó de publicar map -> odom), no solo RViz. Los launch de
`milo_mapeo` además se lo ponen a RViz (`entorno_rviz()`) por si se lanzan sin `robot.sh`.

**Compilar:** `./robot.sh build` (lo hace solo si falta). **Quitarlo:** borrar `parches/install`.
