"""
Ponte entre o mundo ROS 2 e o firmware.

  entrada  /braco/joint_goal   sensor_msgs/JointState  (por nome; juntas omitidas mantêm o último valor)
  saída    /braco/joint_command std_msgs/Float32MultiArray  (vetor na ordem do firmware, já nos limites)
  serviços /braco/set_enable    std_srvs/SetBool   liga/desliga o torque (publica em /braco/enable)
           /braco/home          std_srvs/Trigger   manda o braço para a posição de repouso
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import SetBool, Trigger

from .common import HOME, JOINTS, clamp, load_limits


class CommandBridge(Node):
    def __init__(self):
        super().__init__("braco_command_bridge")
        self.declare_parameter("enable_on_start", False)
        self.limits = load_limits()
        self.goal = dict(HOME)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Float32MultiArray, "braco/joint_command", 10)
        self.pub_enable = self.create_publisher(Bool, "braco/enable", latched)
        self.create_subscription(JointState, "braco/joint_goal", self.on_goal, 10)
        self.create_service(SetBool, "braco/set_enable", self.on_enable)
        self.create_service(Trigger, "braco/home", self.on_home)

        if self.get_parameter("enable_on_start").value:
            self.publish_enable(True)
        self.get_logger().info("ponte pronta: envie metas em /braco/joint_goal")

    def publish_enable(self, on):
        self.pub_enable.publish(Bool(data=on))
        self.get_logger().info("torque " + ("LIGADO" if on else "desligado"))

    def send(self):
        msg = Float32MultiArray()
        msg.data = [float(self.goal[j]) for j in JOINTS]
        self.pub_cmd.publish(msg)

    def on_goal(self, msg: JointState):
        changed = False
        for name, pos in zip(msg.name, msg.position):
            if name not in self.limits or not math.isfinite(pos):
                continue
            lo, hi = self.limits[name]
            v = clamp(pos, lo, hi)
            if v != pos:
                self.get_logger().warning(f"{name}: {pos:.3f} fora do limite, usando {v:.3f}",
                                       throttle_duration_sec=2.0)
            self.goal[name] = v
            changed = True
        if changed:
            self.send()

    def on_enable(self, req, res):
        self.publish_enable(req.data)
        res.success = True
        res.message = "torque ligado" if req.data else "torque desligado"
        return res

    def on_home(self, req, res):
        self.goal = dict(HOME)
        self.send()
        res.success = True
        res.message = "indo para o repouso"
        return res


def main():
    rclpy.init()
    node = CommandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
