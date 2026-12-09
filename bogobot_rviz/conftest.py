"""
Configuración de pytest para el paquete bogobot_rviz.

Pone la carpeta raíz del paquete al inicio de sys.path para que las pruebas
importen el código FUENTE (bogobot_rviz/fk_brazo.py) y no una copia vieja
instalada por colcon en install/.
"""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
