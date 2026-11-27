"""
Move o braço pela linha de comando (graus e milímetros):

  ros2 run braco_control move 0 30 45 -20 0 10      # base ombro cotovelo punho_pitch punho_roll garra_mm
  ros2 run braco_control move --enable 0 0 0 0 0 5   # liga o torque antes
  ros2 run braco_control move --disable              # solta os servos
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from .common import JOINTS


def main():
    ap = argparse.ArgumentParser(description="Comando de juntas em graus (garra em mm).")
    ap.add_argument("valores", nargs="*", type=float,
                    help="base ombro cotovelo punho_pitch punho_roll [garra_mm]")
    ap.add_argument("--enable", action="store_true", help="liga o torque antes de mover")
    ap.add_argument("--disable", action="store_true", help="desliga o torque e sai")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Node("braco_move")

    if args.enable or args.disable:
        cli = node.create_client(SetBool, "braco/set_enable")
        if not cli.wait_for_service(timeout_sec=3.0):
            node.get_logger().error("serviço braco/set_enable não encontrado (a ponte está rodando?)")
            return
        fut = cli.call_async(SetBool.Request(data=not args.disable))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if args.disable:
            node.destroy_node(); rclpy.try_shutdown(); return

    if args.valores:
        if len(args.valores) not in (5, 6):
            ap.error("informe 5 ângulos (graus) e, opcionalmente, a abertura da garra (mm)")
        pub = node.create_publisher(JointState, "braco/joint_goal", 10)
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name = JOINTS[:len(args.valores)]
        msg.position = [math.radians(v) for v in args.valores[:5]]
        if len(args.valores) == 6:
            msg.position.append(args.valores[5] / 1000.0)
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.3)
        node.get_logger().info("meta enviada: " + ", ".join(f"{n}={v:g}" for n, v in zip(msg.name, args.valores)))
    node.destroy_node()
    rclpy.try_shutdown()
