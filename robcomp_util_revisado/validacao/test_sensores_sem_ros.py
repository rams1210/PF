"""Verifica algoritmos sem ROS instalado; não substitui testes com robô/simulador."""
import importlib
import itertools
import math
from pathlib import Path
import sys
import types
import unittest

ROOT = Path(__file__).resolve().parents[1] / 'robcomp_util'
sys.path.insert(0, str(ROOT))

class Node:
    def __init__(self, name='teste'):
        self.name = name
        self.subscriptions = []
    def create_subscription(self, tipo, topico, callback, qos):
        assinatura = types.SimpleNamespace(topic=topico, callback=callback, qos=qos)
        self.subscriptions.append(assinatura)
        return assinatura
    def create_timer(self, periodo, callback):
        return types.SimpleNamespace(period=periodo, callback=callback)
    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a, **k: None)

class QoSProfile:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)

class Policy:
    BEST_EFFORT='BEST_EFFORT'
    RELIABLE='RELIABLE'
    TRANSIENT_LOCAL='TRANSIENT_LOCAL'

for nome in ('rclpy', 'rclpy.node', 'rclpy.qos', 'nav_msgs', 'nav_msgs.msg',
             'sensor_msgs', 'sensor_msgs.msg', 'tf2_msgs', 'tf2_msgs.msg'):
    sys.modules[nome] = types.ModuleType(nome)
sys.modules['rclpy.node'].Node=Node
sys.modules['rclpy.qos'].QoSProfile=QoSProfile
sys.modules['rclpy.qos'].ReliabilityPolicy=Policy
sys.modules['rclpy.qos'].DurabilityPolicy=Policy
for pacote, nomes in [('nav_msgs.msg', ['Odometry', 'OccupancyGrid']),
                     ('sensor_msgs.msg', ['LaserScan']), ('tf2_msgs.msg', ['TFMessage'])]:
    for nome in nomes:
        setattr(sys.modules[pacote], nome, type(nome, (), {}))
execucao=types.ModuleType('robcomp_util.execucao')
execucao.executar=lambda *a, **k: None
sys.modules['robcomp_util.execucao']=execucao

odom_mod=importlib.import_module('robcomp_util.odom')
laser_mod=importlib.import_module('robcomp_util.laser')
amcl_mod=importlib.import_module('robcomp_util.amcl')
NS=types.SimpleNamespace

def quaternion(yaw=0.0, roll=False):
    if roll:
        return NS(x=math.sin(yaw/2), y=0., z=0., w=math.cos(yaw/2))
    return NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))

def odom_msg(x=0., y=0., yaw=0.):
    return NS(header=NS(frame_id='odom'), pose=NS(pose=NS(
        position=NS(x=x, y=y), orientation=quaternion(yaw))))

def scan_msg(n=360, inicio=0., passo=math.pi/180, valores=None):
    return NS(angle_min=inicio, angle_increment=passo, range_min=.1, range_max=10.,
              ranges=valores if valores is not None else [2.] * n)

def map_msg():
    return NS(header=NS(frame_id='map'), info=NS(resolution=.5, width=3, height=2,
        origin=NS(position=NS(x=10., y=20.), orientation=quaternion(math.pi/2))),
        data=[-1, 0, 100, 59, 60, 101])

def tf_msg(parent='map'):
    return NS(transforms=[NS(header=NS(frame_id=parent), child_frame_id='odom',
        transform=NS(translation=NS(x=9.75, y=20.25), rotation=quaternion()))])

class OdomNode(Node, odom_mod.Odom):
    def __init__(self):
        Node.__init__(self)
        odom_mod.Odom.__init__(self)

class LaserNode(Node, laser_mod.Laser):
    def __init__(self):
        Node.__init__(self)
        laser_mod.Laser.__init__(self)

class AMCLNode(Node, amcl_mod.AMCL):
    def __init__(self):
        Node.__init__(self)
        amcl_mod.AMCL.__init__(self)

class SensoresTest(unittest.TestCase):
    def test_odom_construtor_nao_bloqueia(self):
        node=OdomNode()
        self.assertIsNone(node.x)
        self.assertFalse(node.odom_ready)
        self.assertFalse(node.odom_recente())
        self.assertEqual(node.odom_sub.qos.reliability, Policy.BEST_EFFORT)

    def test_odom_quaternion_normalizado(self):
        node=OdomNode()
        msg=odom_msg(1., 2., math.pi/2)
        msg.pose.pose.orientation.z*=8
        msg.pose.pose.orientation.w*=8
        node.odom_callback(msg)
        self.assertTrue(node.odom_recente())
        self.assertAlmostEqual(node.yaw, math.pi/2)
        self.assertEqual((node.x,node.y),(1.,2.))

    def test_quaternions_invalidos(self):
        for q in [(0,0,0,0), (math.nan,0,0,1), (0,0,math.inf,1)]:
            with self.assertRaises(ValueError):
                odom_mod.quaternion_para_euler(q)
        r,p,y=odom_mod.quaternion_para_euler((1e308,1e308,1e308,1e308))
        self.assertTrue(all(math.isfinite(v) for v in (r,p,y)))

    def test_odom_mensagem_invalida_e_antiga(self):
        node=OdomNode()
        node.odom_callback(odom_msg())
        node.ultima_odom-=2
        self.assertFalse(node.odom_recente())
        node.odom_callback(odom_msg(math.nan))
        self.assertFalse(node.odom_ready)

    def test_laser_frente_inclui_fim_do_vetor(self):
        node=LaserNode()
        msg=scan_msg()
        msg.ranges[359]=.2
        node.scan_callback(msg)
        self.assertTrue(node.scan_ready)
        self.assertTrue(node.front_valid)
        self.assertEqual(len(node.front),11)
        self.assertEqual(min(node.front),.2)
        self.assertFalse(node.frente_livre(.5))

    def test_laser_720_amostras_e_inicio_negativo(self):
        node=LaserNode()
        msg=scan_msg(720, -math.pi, math.pi/360)
        msg.ranges[360]=.3
        msg.ranges[540]=.4
        msg.ranges[180]=.5
        node.scan_callback(msg)
        self.assertAlmostEqual(min(node.front),.3)
        self.assertAlmostEqual(min(node.left),.4)
        self.assertAlmostEqual(min(node.right),.5)

    def test_laser_invalido_nao_significa_livre(self):
        for invalido in [0., math.nan, math.inf, -.1, 11.]:
            node=LaserNode()
            msg=scan_msg()
            msg.ranges[0]=invalido
            node.scan_callback(msg)
            self.assertTrue(node.scan_ready)
            self.assertFalse(node.front_valid)
            self.assertFalse(node.frente_livre(.5))
        node=LaserNode()
        node.scan_callback(scan_msg(valores=[math.inf]*360))
        self.assertFalse(node.validos_frente)
        self.assertFalse(node.frente_livre())

    def test_laser_falta_setor_e_msg_invalida(self):
        node=LaserNode()
        node.scan_callback(scan_msg(3, math.pi/2, .01))
        self.assertFalse(node.front_valid)
        self.assertEqual(node.front,[math.inf])
        msg=scan_msg()
        msg.angle_increment=0.
        node.scan_callback(msg)
        self.assertFalse(node.scan_ready)

    def test_laser_recente(self):
        node=LaserNode()
        node.scan_callback(scan_msg())
        self.assertTrue(node.frente_livre(1.))
        node.ultima_leitura-=2
        self.assertFalse(node.scan_recente())
        self.assertFalse(node.frente_livre(1.))

    def test_amcl_independente_da_ordem(self):
        for ordem in itertools.permutations(('map', 'odom', 'tf')):
            node=AMCLNode()
            eventos={'map':(node.map_callback,map_msg()),
                     'odom':(node.odom_callback,odom_msg()), 'tf':(node.tf_callback,tf_msg())}
            for evento in ordem:
                func,msg=eventos[evento]
                func(msg)
            self.assertTrue(node.amcl_ready, ordem)
            self.assertEqual(node.start,(1,0))
            self.assertAlmostEqual(node.x,9.75)
            self.assertAlmostEqual(node.y,20.25)

    def test_mapa_rotacionado_inversao_e_pixel_centro(self):
        node=AMCLNode()
        node.map_callback(map_msg())
        self.assertEqual(node.map_array.tolist(),[[255,0,128],[128,255,0]])
        self.assertEqual(node.map_array.shape,(2,3))
        for linha in range(node.height):
            for coluna in range(node.width):
                x,y=node.map_to_world(coluna,linha)
                self.assertEqual(node.world_to_map(x,y),(linha,coluna))
        # Ponto local x negativo fica fora, em coluna -1, e não na coluna zero.
        x,y=10.,19.99
        self.assertEqual(node.world_to_map(x,y)[1],-1)

    def test_amcl_rejeita_pai_tf_incorreto(self):
        node=AMCLNode()
        node.tf_callback(tf_msg('outro_frame'))
        self.assertFalse(node.tf_ready)

    def test_amcl_rejeita_mapa_e_quaternion_invalidos(self):
        node=AMCLNode()
        msg=map_msg()
        msg.info.resolution=0.
        node.map_callback(msg)
        self.assertFalse(node.map_ready)
        msg=odom_msg()
        msg.pose.pose.orientation=quaternion(.2, roll=True)
        node.odom_callback(msg)
        self.assertFalse(node.odom_ready)

    def test_wrappers_iniciam_sem_ros_real(self):
        for modulo, classe in [('robcomp_util.test_odom','TestOdomNode'),
                              ('robcomp_util.test_laser','TestLaser')]:
            node=getattr(importlib.import_module(modulo),classe)()
            node.control()
        amcl_mod.AMCLNode().control()

if __name__=='__main__':
    unittest.main(verbosity=2)
