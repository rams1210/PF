# SLAM -. Navegação Simultânea e Mapeamento

# EXECUTANDIO O MAPEAMENTO - Cartographer
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True

# PARA SALVAR O MAPA
ros2 run nav2_map_server map_saver_cli -f ~/map

# PARA NAVEGAR NO MAPA - Navigation
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml


# amcl.py

''' Implementa a lógica de obtenção da posição global do robô 

Tópico:                      /amcl_pose
Tipo da mensagem:            geometry_msgs/msg/PoseWithCovarianceStamped
Estrutura da mensagem:       pose.pose.position.x representa a posição do robô no eixo X do mapa (metros);
                             pose.pose.position.y representa a posição do robô no eixo Y do mapa (metros);
                             pose.pose.orientation representa a orientação do robô no mapa.
'''