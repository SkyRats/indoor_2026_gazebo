from imav_autonomy.runtime import HealthSupervisor, run

def main(args=None):
    # Uma thread fica livre para /ap/tf e estados confiaveis enquanto as
    # outras desserializam imagens, LaserScan e demais sensores volumosos.
    run(HealthSupervisor,args,executor_threads=3)
