from imav_autonomy.runtime import HealthSupervisor, run

def main(args=None):
    run(HealthSupervisor,args)
