"""Espera por condicao observavel e sai com codigo de saida.

Existe para nao usar sleep fixo como sincronizacao. Um sleep grande e lento e
mesmo assim falha na maquina carregada; o que se quer saber e se o topico
apareceu, nao se ja passaram cinco segundos.

Sai 0 quando todas as condicoes valem, 1 no estouro do prazo. Roda sempre em
relogio de parede: com use_sim_time ele esperaria por um /clock que e
justamente o que ainda nao existe.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener


class WaitFor(Node):
    def __init__(self, topics, minimum, transform):
        super().__init__('wait_for')
        self.wanted = {topic: 0 for topic in topics}
        self.minimum = minimum
        self.subscriptions_by_topic = {}
        self.transform = transform
        if transform:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)

    def attach(self):
        """Assina o que ja apareceu no grafo; o tipo so e conhecido ai."""
        published = dict(self.get_topic_names_and_types())
        for topic in self.wanted:
            if topic in self.subscriptions_by_topic or topic not in published:
                continue
            types = published[topic]
            if not types:
                continue
            self.subscriptions_by_topic[topic] = self.create_subscription(
                get_message(types[0]), topic,
                lambda msg, t=topic: self.count(t), qos_profile_sensor_data)

    def count(self, topic):
        self.wanted[topic] += 1

    def missing(self):
        out = [t for t, n in self.wanted.items() if n < self.minimum]
        if self.transform:
            parent, child = self.transform
            if not self.buffer.can_transform(parent, child, rclpy.time.Time()):
                out.append(f'tf {parent}->{child}')
        return out


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topics', nargs='+', default=[])
    parser.add_argument('--transform', help='PAI:FILHO')
    parser.add_argument('--min-messages', type=int, default=1)
    parser.add_argument('--timeout', type=float, required=True)
    parser.add_argument('--label', default='condicao')
    known, remaining = parser.parse_known_args(args if args is not None else sys.argv[1:])

    rclpy.init(args=remaining)
    transform = tuple(known.transform.split(':', 1)) if known.transform else None
    node = WaitFor(known.topics, known.min_messages, transform)
    deadline = time.monotonic() + known.timeout
    missing = node.missing()
    try:
        while missing and time.monotonic() < deadline:
            node.attach()
            rclpy.spin_once(node, timeout_sec=0.2)
            missing = node.missing()
    except KeyboardInterrupt:
        missing = ['interrompido']
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if missing:
        print(f'[wait_for] {known.label}: FALTA {", ".join(missing)} '
              f'apos {known.timeout:.0f}s', file=sys.stderr)
        return 1
    print(f'[wait_for] {known.label}: ok')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
