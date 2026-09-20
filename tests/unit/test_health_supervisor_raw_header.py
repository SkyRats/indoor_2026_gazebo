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


def test_the_camera_is_proved_alive_by_its_camera_info_not_by_receiving_whole_images():
    """ADR 0028: receber tres imagens 640x480 so para ler o carimbo custava 71 %
    de um nucleo. O camera_info sai do mesmo driver, no mesmo ciclo, com o mesmo
    carimbo; a prova de vida fica registrada sob o nome do topico da IMAGEM."""
    import inspect
    from types import SimpleNamespace as NS
    from imav_autonomy import runtime
    stamps = []
    node = NS(seen={}, observe_stamp=lambda topic, stamp: stamps.append((topic, stamp)) or True)
    message = NS(header=NS(stamp=NS(sec=12, nanosec=500_000_000)))
    runtime.HealthSupervisor.observe_camera_info(node, '/down_cam/image_raw', message)
    assert stamps == [('/down_cam/image_raw', 12.5)] and '/down_cam/image_raw' in node.seen
    node = NS(seen={}, observe_stamp=lambda topic, stamp: False)      # carimbo velho ou repetido
    runtime.HealthSupervisor.observe_camera_info(node, '/down_cam/image_raw', message)
    assert node.seen == {}
    source = inspect.getsource(runtime.HealthSupervisor.__init__)
    assert "'/camera_info'" in source and 'observe_image_raw(t,raw)' not in source
