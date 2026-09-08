"""Seguranca: modelos puros, sem ROS, testaveis isoladamente.

braking_model e temporal_obstacle_filter nao importam rclpy de proposito: sao
funcoes e uma classe pequena, cobertas por teste unitario que roda sem ROS de
pe. Quem as conecta ao ROS e imav_autonomy.runtime.
"""
