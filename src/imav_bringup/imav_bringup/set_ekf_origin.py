"""Define a origem do EKF quando nao ha GPS.

POR QUE ISTO E NECESSARIO
  Sem GPS o EKF3 nao tem de onde tirar uma origem global. A odometria visual
  da posicao RELATIVA, nao absoluta, entao ela sozinha nao resolve: o
  ArduPilot fica preso em "AHRS: waiting for home" e recusa armar com
  "PreArm: Need Position Estimate", por melhor que a visao esteja.
  SET_GPS_GLOBAL_ORIGIN fixa um lat/lon/alt arbitrario como referencia.

QUANDO RODAR
  Depois que o SITL subiu E o /ap/tf ja esta publicando; antes disso o EKF
  ignora em silencio. Por isso a confirmacao e lida de volta.

PORTA
  O SITL escuta MAVLink em TCP 5760 + 10*instancia, e as portas 5762/5763
  ficam livres para clientes extras como este. O MAVProxy, quando existe,
  toma a 5760.
"""
import argparse
import sys
import time

#: Origem padrao do SITL (CMAC, Canberra). Arbitraria de proposito.
LAT, LON, ALT = -35.3632621, 149.1652374, 584.0


def main(argv=None):
    parser = argparse.ArgumentParser(description='Envia SET_GPS_GLOBAL_ORIGIN.')
    parser.add_argument('--instance', type=int, default=0)
    parser.add_argument('--endpoint', help='sobrescreve o endpoint MAVLink')
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args(argv)

    from pymavlink import mavutil
    endpoint = args.endpoint or f'tcp:127.0.0.1:{5762 + 10 * args.instance}'
    link = mavutil.mavlink_connection(endpoint)
    print(f'  aguardando heartbeat em {endpoint} ...')
    if not link.wait_heartbeat(timeout=args.timeout):
        print('  sem heartbeat — o SITL esta no ar?', file=sys.stderr)
        return 1
    print(f'  conectado: sistema {link.target_system}')

    link.mav.set_gps_global_origin_send(
        link.target_system, int(LAT * 1e7), int(LON * 1e7), int(ALT * 1000))
    print(f'  SET_GPS_GLOBAL_ORIGIN enviado ({LAT}, {LON}, {ALT} m)')

    # Le de volta: sem isso nao da para distinguir "aceitou" de "ignorou em
    # silencio", e o ArduPilot ignora se o EKF ainda nao inicializou.
    end = time.time() + 10
    while time.time() < end:
        message = link.recv_match(type='GPS_GLOBAL_ORIGIN', blocking=True, timeout=1)
        if message:
            print(f'  CONFIRMADO pelo veiculo: ({message.latitude / 1e7:.7f}, '
                  f'{message.longitude / 1e7:.7f}, {message.altitude / 1000:.1f} m)')
            return 0
    print('  origem enviada mas NAO confirmada — o EKF pode nao ter inicializado.',
          file=sys.stderr)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
