#!/usr/bin/env python3
"""Tela da estacao para a Missao 2: mostra, grande, quantos bonecos o drone
contou na sala escura.

Rulebook V5 4.4.3: "the number of babies in the room must be determined
automatically and the value displayed on a screen ... only the final value
matters". Este script so LE `/mission2/baby_count` (publicado a bordo pelo
`room_inspect`) e escreve no terminal; nao calcula nem corrige nada — quem mexe
no numero a partir da estacao derruba o fator de autonomia.

Uso: `source <(./tools/imav env); python3 tools/show_baby_count.py`
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DIGITS = {
    '0': ('###', '# #', '# #', '# #', '###'), '1': ('  #', '  #', '  #', '  #', '  #'),
    '2': ('###', '  #', '###', '#  ', '###'), '3': ('###', '  #', '###', '  #', '###'),
    '4': ('# #', '# #', '###', '  #', '  #'), '5': ('###', '#  ', '###', '  #', '###'),
    '6': ('###', '#  ', '###', '# #', '###'), '7': ('###', '  #', '  #', '  #', '  #'),
    '8': ('###', '# #', '###', '# #', '###'), '9': ('###', '# #', '###', '  #', '###')}


def banner(number):
    rows = [''.join(DIGITS[d][row].replace('#', '██').replace(' ', '  ')+'   ' for d in str(number))
            for row in range(5)]
    return '\n'.join('    '+row for row in rows)


class Screen(Node):
    def __init__(self):
        super().__init__('baby_count_screen')
        self.shown = None
        self.create_subscription(String, '/mission2/baby_count', self.on_count, 10)
        print('aguardando /mission2/baby_count ...', flush=True)

    def on_count(self, msg):
        try:
            data = json.loads(msg.data)
            key = (int(data['count']), bool(data['final']))
        except (ValueError, KeyError, TypeError):
            return
        if key == self.shown:
            return
        self.shown = key
        label = 'BEBES NA SALA — VALOR FINAL' if key[1] else 'bebes contados ate agora'
        print('\033[2J\033[H\n'+banner(key[0])+f'\n\n    {label}\n', flush=True)


def main():
    rclpy.init()
    node = Screen()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
