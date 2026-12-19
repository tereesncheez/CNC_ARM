# CNC_ARM

Control del brazo físico desde Arduino y una interfaz de Python. La interfaz muestra la posición medida del hombro y del codo, las órdenes de los servos de base y pinza y el estado de la conexión.

**Antes de mover el brazo**, revisa el cableado, la calibración y el recorrido disponible. En el firmware principal, `USAR_LIMITES` está en `false`, por lo que los límites configurados para hombro y codo están desactivados.

## Arranque

1. Abre [brazo_repo.ino](brazo_repo/brazo_repo.ino) en Arduino IDE con la biblioteca Servo. Selecciona la placa y el puerto, carga el programa y cierra el monitor serie.
2. Desde la raíz del repositorio, instala las dependencias y abre la interfaz con Python 3.12.

   ```sh
   python -m pip install -r pc/requirements.txt
   python pc/run_gui.py
   ```

3. Selecciona el puerto del Arduino y pulsa **Connect**. La comunicación usa 115200 baudios. Pulsa **R** para actualizar los puertos. Comprueba las lecturas antes de enviar movimientos.

## Carpetas

- [brazo_repo/](brazo_repo/) contiene el firmware principal.
- [pc/](pc/) contiene el lanzador y las dependencias. Mantén [pc/brazo/](pc/brazo/) junto a `run_gui.py`. Incluye los controles, el enlace serie, la visualización, la cinemática, las rutas y las secuencias.
- [pid/](pid/README.md) reúne el firmware de ensayo, los registros, el análisis en MATLAB y la documentación. Para usar los scripts opcionales de [pc_extras](pid/pc_extras/), cópialos junto a `pc/run_gui.py`.

## Diagnóstico opcional

Cada prueba sustituye el programa de la placa. Vuelve a cargar el firmware principal antes de usar la interfaz.

- [buscar_pinza/](buscar_pinza/) permite comprobar los ángulos de apertura y cierre de la pinza.
- [prueba_servos/](prueba_servos/) mueve automáticamente los servos de base y pinza al arrancar.
- [prueba_shoulder/](prueba_shoulder/) aplica pulsos de 300 ms a potencia máxima sin PID ni límites. El código activo usa D5, D6, D7 y A1, aunque los comentarios originales mencionan el codo. Verifica los pines antes de usarlo.
