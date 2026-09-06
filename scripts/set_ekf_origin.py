#!/usr/bin/env python3
"""Define a origem do EKF quando nao ha GPS.

POR QUE ISTO E NECESSARIO
  Sem GPS o EKF3 nao tem de onde tirar uma origem global. A odometria visual
  da posicao RELATIVA, nao absoluta, entao ela sozinha nao resolve: o
  ArduPilot fica preso em "AHRS: waiting for home" e recusa armar com
  "PreArm: Need Position Estimate", por mais boa que a visao esteja.

  SET_GPS_GLOBAL_ORIGIN resolve: fixa um lat/lon/alt arbitrario como origem.
  O valor nao precisa ser o lugar real — so precisa existir, para que as
  conversoes de coordenada tenham referencia. Uso a origem padrao do SITL.

USO
  Depois que o SITL subiu E o /ap/tf ja esta publicando (senao o EKF rejeita):
      python3 scripts/set_ekf_origin.py

POR QUE TCP 5762, E NAO UDP 14550/14551
  O sim_vehicle.py sobe o MAVProxy com UM unico '--out 127.0.0.1:14550', e
  esse ja costuma estar tomado pelo QGroundControl. O 14551 nao existe: um
  'udpin' ali fica bloqueado para sempre esperando um heartbeat que nunca vem.
  O proprio SITL, porem, escuta em tcp 5760 (MAVProxy), 5762 e 5763 — as duas
  ultimas ficam livres justamente para clientes extras como este.
"""
import sys
import time

from pymavlink import mavutil

# Origem padrao do SITL (CMAC, Canberra). Arbitraria de proposito.
LAT, LON, ALT = -35.3632621, 149.1652374, 584.0


def main():
    end = sys.argv[1] if len(sys.argv) > 1 else 'tcp:127.0.0.1:5762'
    m = mavutil.mavlink_connection(end)
    print(f'  aguardando heartbeat em {end} ...')
    if not m.wait_heartbeat(timeout=30):
        print('  sem heartbeat — o SITL esta no ar?')
        return 1
    print(f'  conectado: sistema {m.target_system}')

    m.mav.set_gps_global_origin_send(
        m.target_system,
        int(LAT * 1e7), int(LON * 1e7), int(ALT * 1000))
    print(f'  SET_GPS_GLOBAL_ORIGIN enviado ({LAT}, {LON}, {ALT} m)')

    # Confirma lendo o GPS_GLOBAL_ORIGIN de volta. Sem esta checagem nao da
    # para distinguir "aceitou" de "ignorou em silencio" — e o ArduPilot
    # ignora se o EKF ainda nao inicializou.
    t0 = time.time()
    while time.time() - t0 < 10:
        msg = m.recv_match(type='GPS_GLOBAL_ORIGIN', blocking=True, timeout=1)
        if msg:
            print(f'  CONFIRMADO pelo veiculo: '
                  f'({msg.latitude/1e7:.7f}, {msg.longitude/1e7:.7f}, '
                  f'{msg.altitude/1000:.1f} m)')
            return 0
    print('  origem enviada mas NAO confirmada — o EKF pode nao ter inicializado')
    print('  ainda. Verifique se /ap/tf esta publicando e rode de novo.')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
