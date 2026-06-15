# LiDAR Superficies Interactivas

Aplicacion de escritorio en Python para usar un sensor LiDAR como superficie interactiva. El sistema lee puntos del LiDAR por puerto serial, los dibuja en pantalla y permite convertir una zona fisica frente al sensor en una superficie tipo touch o en una matriz de zonas.

## Que hace el proyecto

El proyecto permite conectar un LiDAR compatible con comandos tipo RPLIDAR por puerto COM y visualizar sus mediciones en tiempo real. A partir de esos puntos, la aplicacion define un area activa llamada FOI/ROI, que representa la superficie fisica que se quiere usar como interfaz.

Dentro de esa area activa el sistema puede trabajar de dos formas:

- **Superficie Touch:** calcula el centro de los puntos detectados dentro del area activa y lo traduce a coordenadas de la pantalla de Windows. Esto permite mover el cursor del mouse usando la posicion detectada por el LiDAR. Tambien puede generar un click si detecta una presencia breve, similar a un tap.
- **Zonas:** divide el area activa en una cuadricula configurable de filas y columnas. Cuando el LiDAR detecta presencia dentro del area, la aplicacion identifica en que zona ocurrio la interaccion y registra eventos de entrada/salida.

## Archivos principales

- `Lidar_Touch/main.py`: aplicacion principal. Contiene la interfaz, conexion serial, parser de datos del LiDAR, visualizacion, calibracion FOI/ROI, modo touch y modo zonas.
- `requirements.txt`: dependencias necesarias para ejecutar la aplicacion.

El directorio `__pycache__` no es necesario para ejecutar ni distribuir el proyecto; es generado automaticamente por Python.

## Requisitos

- Windows.
- Python 3.11 recomendado.
- Sensor LiDAR compatible con el flujo de comandos usado por el script.
- Conexion serial disponible como puerto COM.

Dependencias de Python:

```bash
pip install -r requirements.txt
```

## Como ejecutar

Desde la carpeta raiz del proyecto:

```bash
python .\Lidar_Touch\main.py
```

Al abrirse la aplicacion se muestra una ventana llamada `LiDAR MVP - Paso 3 (Touch MVP)`.

## Flujo de uso

1. Conectar el LiDAR al equipo.
2. Abrir la aplicacion.
3. Presionar `Refrescar` para detectar los puertos COM disponibles.
4. Seleccionar el puerto COM correcto.
5. Seleccionar el baudrate. El valor inicial es `115200`.
6. Presionar `Conectar`.
7. Presionar `Start` para iniciar el escaneo del LiDAR.
8. Ajustar la FOI/ROI con los valores `xmin`, `xmax`, `ymin`, `ymax`.
9. Presionar `Aplicar FOI`.
10. Elegir el modo de interaccion: `Superficie Touch` o `Zonas`.

## FOI / ROI

La FOI/ROI es el rectangulo que representa la superficie fisica que se quiere usar como area interactiva. Solo los puntos detectados dentro de ese rectangulo se consideran para la interaccion.

Los valores se expresan en coordenadas del LiDAR:

- `xmin`: limite izquierdo del area.
- `xmax`: limite derecho del area.
- `ymin`: limite inferior del area.
- `ymax`: limite superior del area.

Para calibrar correctamente:

1. Colocar el LiDAR en su posicion final.
2. Activar el escaneo.
3. Observar los puntos en la grafica.
4. Ajustar los limites hasta que el rectangulo rojo coincida con la superficie real.
5. Probar presencia dentro de la superficie y revisar que los puntos caigan dentro del rectangulo.

## Modo Superficie Touch

En este modo la aplicacion toma los puntos detectados dentro de la FOI/ROI, calcula un centroide y lo mapea a la pantalla principal de Windows.

Opciones disponibles:

- `Activar TOUCH`: habilita o deshabilita el movimiento del cursor.
- `Click por tap rapido`: genera click izquierdo cuando se detecta una presencia corta.
- `Tap max (ms)`: duracion maxima para considerar una interaccion como tap.
- `Tap max movimiento (mm)`: movimiento maximo permitido durante el tap.
- `Perdida presencia (ms)`: tiempo de tolerancia antes de considerar que ya no hay presencia.

Este modo puede servir para instalaciones interactivas donde una pared, mesa o proyeccion se comporta como superficie de control.

## Modo Zonas

En este modo la FOI/ROI se divide en una cuadricula. La cantidad de filas y columnas se puede configurar desde la interfaz.

La aplicacion detecta en que celda ocurre la presencia y muestra eventos como:

- `ENTER zona (fila,columna)`
- `EXIT zona (fila,columna)`

Este modo es util cuando la experiencia requiere botones o areas independientes en lugar de control continuo del cursor.

## Simulacion

La aplicacion puede mostrar puntos simulados cuando no hay datos reales parseados desde el LiDAR. Esto permite probar la interfaz, la FOI/ROI y los modos de interaccion sin hardware conectado.

La opcion `Usar puntos SERIAL (parseados)` indica que se intentaran usar puntos reales del LiDAR. Si no hay un barrido serial disponible, el sistema usa puntos simulados para mantener la visualizacion activa.

## Notas tecnicas

- El control del cursor usa APIs de Windows mediante `ctypes.windll.user32`.
- La lectura serial se realiza con `pyserial`.
- La grafica se dibuja con `pyqtgraph`.
- La interfaz esta construida con `PySide6`.
- El script envia comandos de inicio/parada similares al protocolo RPLIDAR: `STOP`, `SET_MOTOR_PWM` y `SCAN`.
- El parser espera nodos legacy de escaneo de 5 bytes.

## Consideraciones

- Antes de usarlo en una instalacion final, es necesario calibrar bien la posicion fisica del LiDAR y los limites de la FOI/ROI.
- El comportamiento del cursor depende de que la pantalla principal de Windows corresponda a la superficie que se quiere controlar.
- Si el sensor esta montado con otra orientacion, puede ser necesario ajustar la inversion de ejes en el codigo.
