"""Anota en el archivo de lugares del mapa la pose donde está Martha ahora.

    ros2 run andesrobot_navigation marcar_lugar sofa /maps/<mapa>_lugares.yaml
    (desde el PC: ./robot.sh lugar sofa, con ./robot.sh nav <mapa> corriendo)

Lee la TF map -> base_footprint (la que da AMCL) y la guarda como sofa: {x, y, yaw}. Hay que
parar a Martha donde debe quedar y mirando hacia donde debe mirar al llegar.
"""
import math
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from andesrobot_navigation import ubicaciones as U


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 2:
        print('Uso: marcar_lugar <nombre> <archivo_lugares.yaml>')
        return 1
    nombre, archivo = args
    rclpy.init()
    node = rclpy.create_node('marcar_lugar')
    buffer = Buffer()
    TransformListener(buffer, node)
    fin = node.get_clock().now() + Duration(seconds=5.0)
    tf = None
    while rclpy.ok() and tf is None and node.get_clock().now() < fin:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buffer.can_transform('map', 'base_footprint', Time()):
            tf = buffer.lookup_transform('map', 'base_footprint', Time())
    node.destroy_node()
    rclpy.shutdown()
    if tf is None:
        print('No llega la TF map -> base_footprint: ¿está corriendo ./robot.sh nav <mapa> '
              'y Martha localizada?')
        return 1
    t, q = tf.transform.translation, tf.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    reemplazo = U.save(archivo, nombre, t.x, t.y, yaw)
    print(f'{"Corregido" if reemplazo else "Anotado"} {nombre}: x={t.x:.3f} y={t.y:.3f} '
          f'yaw={yaw:.3f} en {archivo}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
