"""health_supervisor lia tres fluxos de imagem (~75 Hz, 640x480 bgr8) so para
ler `header.stamp`, e a desserializacao completa custava 56% de CPU (medido
em 14/set/2026). `header_stamp_from_raw` le o carimbo direto do CDR
(encapsulamento CDR_LE padrao do ROS 2: 4 bytes de header + std_msgs/Header),
sem desserializar a imagem inteira, com um fallback seguro para bytes que nao
seguem esse layout — nunca deixando excecao escapar do executor."""
import pytest

pytest.importorskip('rclpy')
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from imav_autonomy.runtime import header_stamp_from_raw


def _image_with_stamp(sec, nanosec):
    msg = Image()
    msg.header = Header()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    msg.header.frame_id = 'zed_mini_left'
    msg.height = 2
    msg.width = 2
    msg.encoding = 'bgr8'
    msg.step = 6
    msg.data = bytes(12)
    return msg


def test_reads_the_stamp_from_a_real_serialized_image():
    msg = _image_with_stamp(1234, 567_000_000)
    raw = serialize_message(msg)
    stamp = header_stamp_from_raw(raw)
    assert stamp == pytest.approx(1234 + 567_000_000 / 1e9)


def test_short_garbage_returns_none_without_raising():
    assert header_stamp_from_raw(b'') is None
    assert header_stamp_from_raw(b'\x00\x01\x00') is None


def test_garbage_that_fails_full_deserialization_returns_none_without_raising():
    # Marcador de encapsulacao diferente de CDR_LE: cai para
    # deserialize_message, que falha com lixo puro. A leitura ruim nao pode
    # derrubar quem protege (invariante 3).
    assert header_stamp_from_raw(b'\x00\x00\x00\x00' + b'\xff' * 40) is None
