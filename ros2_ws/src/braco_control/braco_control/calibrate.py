"""
Calibração dos servos, um canal por vez, ANTES de montar os horns.

  ros2 run braco_control calibrate

Comandos (Enter depois de cada um):
  c <n>        escolhe o canal do PCA9685 (0..15)
  <número>     vai direto para esse pulso em µs (ex.: 1500)
  + / -        ±10 µs        ++ / --  ±50 µs
  zero         marca o pulso atual como posição zero da junta (braço reto para cima)
  min / max    marca o batente inferior / superior do servo
  sinal        inverte o sentido da junta (se ela gira ao contrário do RViz)
  solta        tira o pulso deste canal (volta ao controle normal)
  tabela       imprime os valores para colar em firmware/main/calib.c
  q            sai (solta todos os canais)
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Int32MultiArray

from .common import JOINTS

US_MIN, US_MAX = 450, 2550


class Calibrator(Node):
    def __init__(self):
        super().__init__("braco_calibrate")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_raw = self.create_publisher(Int32MultiArray, "braco/servo_raw", 10)
        self.pub_en = self.create_publisher(Bool, "braco/enable", latched)
        self.data = {ch: {"zero": None, "min": None, "max": None, "sign": 1} for ch in range(len(JOINTS))}

    def raw(self, ch, us):
        self.pub_raw.publish(Int32MultiArray(data=[int(ch), int(us)]))
        rclpy.spin_once(self, timeout_sec=0.05)

    def enable(self, on):
        self.pub_en.publish(Bool(data=on))
        rclpy.spin_once(self, timeout_sec=0.05)

    def table(self):
        print("\nValores para firmware/main/calib.c ('—' = não medido; mantenha o valor atual):")
        for ch, name in enumerate(JOINTS):
            d = self.data[ch]
            fmt = lambda v: f"{v}.0f" if v is not None else "—"
            sentido = "manter o sinal" if d["sign"] > 0 else "INVERTER o sinal de us_per_unit"
            print(f"  {name:18s} (canal {ch}): .center_us = {fmt(d['zero'])}, .min_us = {fmt(d['min'])}, "
                  f".max_us = {fmt(d['max'])}  ->  {sentido}")
        print()


def main():
    rclpy.init()
    node = Calibrator()
    print(__doc__)
    t0 = time.time()
    while node.pub_raw.get_subscription_count() == 0 and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.pub_raw.get_subscription_count() == 0:
        print("AVISO: ninguém assina braco/servo_raw. O ESP32 está conectado ao agente?\n")
    node.enable(True)
    ch, us = 0, 1500
    try:
        while True:
            cmd = input(f"[canal {ch} | {us} µs] > ").strip().lower()
            if not cmd:
                continue
            if cmd == "q":
                break
            if cmd.startswith("c "):
                ch = max(0, min(15, int(cmd.split()[1]))); us = 1500
                print("  ATENÇÃO: o servo vai para 1500 µs (meio do curso). Faça isso sem o horn montado.")
                node.raw(ch, us); continue
            if cmd in ("+", "-", "++", "--"):
                us += {"+": 10, "-": -10, "++": 50, "--": -50}[cmd]
            elif cmd.lstrip("-").isdigit():
                us = int(cmd)
            elif cmd in ("zero", "min", "max"):
                if ch < len(JOINTS):
                    node.data[ch][cmd] = us; print(f"  {cmd} = {us} µs")
                continue
            elif cmd == "sinal":
                if ch < len(JOINTS):
                    node.data[ch]["sign"] *= -1; print(f"  sentido = {node.data[ch]['sign']:+d}")
                continue
            elif cmd == "solta":
                node.raw(ch, 0); continue
            elif cmd == "tabela":
                node.table(); continue
            else:
                print("  comando desconhecido"); continue
            us = max(US_MIN, min(US_MAX, us))
            node.raw(ch, us)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.raw(-1, 0)          # limpa todos os pulsos de calibração
        node.table()
        node.destroy_node()
        rclpy.try_shutdown()
