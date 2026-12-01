# Modelos de visión

**En palabras simples:** un «modelo» es el archivo (`.pt`) con lo que una red neuronal aprendió:
se le da una imagen y dice qué objetos hay y dónde. Esta carpeta guarda esos archivos. Casi todo
lo que hay aquí pesa mucho y se puede volver a bajar o a generar, así que **no** va al
repositorio; solo van los tres que el robot real necesita para funcionar recién clonado:

| Archivo | Qué reconoce | De dónde salió | Quién lo usa |
|---|---|---|---|
| `objetos/best.pt` | 9 clases: `bottle`, `bowl`, `redbull`, `card`, `bag`, `pringles`, `rubik`, `fork`, `spoon` | equipo de Visión, YOLO11n, corrida `robocup_yolo11n_20261128_091544_4e07b4` (datos en `objetos/model_info.json`: mAP50 de prueba 0,876) | `deteccion_node` (`./robot.sh camara ... modelo:=objetos`, `./robot.sh brazo-pc`, `./robot.sh todo`), `objeto_node` |
| `objetos/best.onnx` | el mismo modelo en formato ONNX | equipo de Visión | nadie todavía (la imagen de Docker no trae `onnxruntime`) |
| `bolsa/best.pt` | el asa de una bolsa (3 puntos: base, punta, base) | equipo de Visión, YOLO11n-pose, **versión 2** (entrenada el 29-nov-2026, puesta el 1-dic; la v1 del 24-nov queda en `bolsa/anterior_2026-11-24/`, solo en el PC). Bolsa de papel en Gazebo: 4 de 4 | `bolsa_node` |
| `entrenamientos/manija_pose/weights/best.pt` | la manija de la puerta (3 puntos) | entrenado aquí con imágenes de la simulación (`scripts/entrenar_manija.py`) | `manija_node` |

Los modelos de objetos anteriores quedan solo en el PC (`objetos/anterior_AAAA-MM-DD/`), para
comparar.

**Cambiar el modelo de objetos por uno nuevo:** mover `objetos/best.pt` y `model_info.json` a una
carpeta `objetos/anterior_<fecha>/` y copiar los nuevos con los mismos nombres. Si cambian los
nombres de las clases, avisar a HRI: su orquestador compara el nombre exacto (hoy espera
`redbull_can` y `rubik_cube`, y este modelo dice `redbull` y `rubik`; ver
`docs/comunicaciones/README.md`).

Lo demás que aparece en esta carpeta en el PC (y no en git): los pesos de YOLOE y YOLOv8 que
Ultralytics baja solo, `gazebo/` (los objetos 3D de la simulación, los baja
`scripts/descargar_objetos.py`), las entregas `.zip` del equipo y las corridas de entrenamiento.
