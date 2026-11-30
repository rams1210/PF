"""Regressões de estados e integração. Usa stubs: NÃO testa ROS, visão ou hardware."""
import copy
import contextlib
import io
import importlib
import math
from pathlib import Path
import sys
import time
import types
import unittest
from unittest.mock import patch

import test_sensores_sem_ros as sensores
NS = types.SimpleNamespace

class Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)

class Twist:
    def __init__(self):
        self.linear=NS(x=0.,y=0.,z=0.)
        self.angular=NS(x=0.,y=0.,z=0.)

class Point(Msg):
    def __init__(self,x=0.,y=0.,z=0.):
        super().__init__(x=x,y=y,z=z)

class PubSubAPS(Msg):
    @classmethod
    def get_fields_and_field_types(cls):
        return {'counter':'int8','time':'double'}

class Logger:
    def __init__(self): self.logs=[]
    def info(self,*a,**k):self.logs.append(a)
    warning=warn=error=info

class Timer:
    def __init__(self,p,c): self.period=p;self.callback=c;self.cancelled=False
    def cancel(self): self.cancelled=True

class Publisher:
    def __init__(self):self.sent=[]
    def publish(self,msg):self.sent.append(copy.deepcopy(msg))

class Time:
    def __init__(self,t):self.nanoseconds=int(t*1e9)
    def __sub__(self,other):return NS(nanoseconds=self.nanoseconds-other.nanoseconds)
    def to_msg(self):return NS(sec=self.nanoseconds//10**9,nanosec=self.nanoseconds%10**9)

Node = sensores.Node
old_init=Node.__init__
def node_init(self,name='teste'):
    old_init(self,name)
    self.t=0.;self.timers=[];self.pubs=[];self.logger=Logger()
Node.__init__=node_init
Node.overrides={}
Node.get_logger=lambda self:self.logger
Node.get_clock=lambda self:NS(now=lambda:Time(self.t))
Node.create_publisher=lambda self,*a,**k: self.pubs.append(Publisher()) or self.pubs[-1]
Node.declare_parameter=lambda self,n,v:NS(value=self.overrides.get(n,v))
Node.get_name=lambda self:self.name
Node.destroy_node=lambda self:None
Node.destroy_timer=lambda self,t:None
def create_timer(self,p,c):
    timer=Timer(p,c);self.timers.append(timer);return timer
Node.create_timer=create_timer
sys.modules['rclpy'].spin_once=lambda *a,**k:None

for pkg in ['geometry_msgs','geometry_msgs.msg','std_msgs','std_msgs.msg',
            'robcomp_interfaces','robcomp_interfaces.msg','cv2','cv_bridge']:
    sys.modules[pkg]=types.ModuleType(pkg)
sys.modules['geometry_msgs.msg'].Twist=Twist
sys.modules['geometry_msgs.msg'].Point=Point
for name in ['Float64','String','Bool']:
    setattr(sys.modules['std_msgs.msg'],name,Msg)
sys.modules['robcomp_interfaces.msg'].PubSubAPS=PubSubAPS
sys.modules['robcomp_interfaces.msg'].TaginfoArray=Msg
for name in ['Image','CompressedImage']:
    setattr(sys.modules['sensor_msgs.msg'],name,Msg)
cv2=sys.modules['cv2']
cv2.error=type('CVError',(Exception,),{})
cv2.MORPH_RECT=0
cv2.getStructuringElement=lambda *a:None
cv2.destroyAllWindows=lambda:None
sys.modules['cv_bridge'].CvBridge=type('CvBridge',(),{})
sys.modules['cv_bridge'].CvBridgeError=type('CvBridgeError',(Exception,),{})

pubmod=importlib.import_module('robcomp_util.publisher')
submod=importlib.import_module('robcomp_util.subscriber')
imgmod=importlib.import_module('robcomp_util.image_subscriber')
line=importlib.import_module('robcomp_util.seguelinha')
andar=importlib.import_module('robcomp_util.andar')
goto=importlib.import_module('robcomp_util.goto')
coleta=importlib.import_module('robcomp_util.pega_creeper')
garra=importlib.import_module('robcomp_util.garra')

class IntegracaoTest(unittest.TestCase):
    def setUp(self): Node.overrides={}
    def test_contador_zero_e_limite_da_interface(self):
        node=pubmod.Publisher()
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(130): node.control()
        self.assertEqual(node.vel_pub.sent[0].counter,0)
        self.assertEqual(node.vel_pub.sent[-1].counter,127)
        self.assertEqual(len(node.vel_pub.sent),128)
        self.assertTrue(node.timer.cancelled)
    def test_subscriber_nao_descarta_zero(self):
        node=submod.Subscriber()
        node.odom_callback(NS(counter=0,time=time.time()))
        output=io.StringIO()
        with contextlib.redirect_stdout(output): node.control()
        self.assertEqual(node.current_msg,0)
        self.assertIn('mensagem: 0',output.getvalue())
    def test_flag_false_e_true(self):
        node=imgmod.ImageNode()
        node.flag_callback(NS(data='false'))
        self.assertFalse(node.runnable)
        node.flag_callback(NS(data='true'))
        self.assertTrue(node.runnable)
        node.flag_callback(NS(data='qualquer coisa'))
        self.assertTrue(node.runnable)
    def test_linha_para_sem_sensor_antigo_invalido(self):
        node=line.SegueLinha()
        node.control();self.assertEqual(node.twist.linear.x,0.)
        node.erro_callback(NS(data=.2));node.control()
        self.assertGreater(node.twist.linear.x,0.)
        self.assertLess(node.twist.angular.z,0.)
        node.ultima_mensagem-=3.;node.control()
        self.assertEqual(node.twist.linear.x,0.)
        node.erro_callback(NS(data=math.nan));node.control()
        self.assertEqual(node.twist.linear.x,0.)
        node.stop();node.control();node.control()
        self.assertEqual(node.robot_state,'done')
    def test_andar_tempo_e_distancia_zero(self):
        node=andar.Andar();node.reset(0.);node.control();node.control()
        self.assertEqual(node.robot_state,'done')
        node.reset(.3);node.t=.5;node.control()
        self.assertAlmostEqual(node.twist.linear.x,.3)
        node.t=1.;node.control();self.assertEqual(node.twist.linear.x,0.)
        node.control();node.control();self.assertEqual(node.robot_state,'done')
    def test_goto_espera_odom_para_e_nao_divide_zero(self):
        node=goto.GoTo();node.reset(Point(x=1.))
        node.control();self.assertEqual(node.twist.linear.x,0.)
        node.odom_callback(sensores.odom_msg(0.,0.,0.))
        node.control();node.control()
        self.assertGreater(node.twist.linear.x,0.)
        node.ultima_odom-=3;node.control()
        self.assertEqual(node.twist.linear.x,0.)
        node.odom_callback(sensores.odom_msg(1.,0.,math.pi))
        node.control();node.control();node.control()
        self.assertEqual(node.robot_state,'done')
        self.assertEqual(node.twist.angular.z,0.)
    def nova_coleta(self):
        Node.overrides={'cor':'green','id':150}
        node=coleta.PegaCreeper()
        node.frame=NS(shape=(480,640,3))
        node.scan_ready=True;node.front_valid=True;node.front=[.25]
        node.ultima_leitura=time.monotonic()
        node.ultima_imagem=node.ultima_tag=time.monotonic()
        alvo={'id':150,'color':'green','center':(320.,240.)}
        node._alvo_atual=lambda:alvo
        return node
    def test_coleta_espera_sensores(self):
        Node.overrides={'cor':'green','id':150}
        node=coleta.PegaCreeper();node.control()
        self.assertEqual(node.twist.linear.x,0.)
        self.assertEqual(node.twist.angular.z,0.)
    def test_coleta_um_timer_e_stop_avanca_pega(self):
        node=self.nova_coleta()
        self.assertEqual(len(node.timers),1)
        node.reset(.05)
        self.assertEqual(len(node.timers),1)
        node.stop();self.assertEqual(node.robot_state,'pega')
        self.assertFalse(node.ctrl_timer.cancelled)
    def test_coleta_fluxo_nominal_garra_completo(self):
        node=self.nova_coleta()
        node.robot_state='aproximar';node.control()
        self.assertEqual(node.robot_state,'finaliza')
        node.control()  # mid
        self.assertEqual(node.ombro_pub.sent[-1].data,0.)
        node.t=2.1;node.control()  # open
        self.assertEqual(node.garra_pub.sent[-1].data,-1.)
        node.t=4.2;node.control()  # reset avanço 5cm
        self.assertEqual(node.robot_state,'andar')
        node.front=[.20];node.t=5.3;node.control();node.control()
        self.assertEqual(node.robot_state,'pega')
        node.control()  # close: o critério precisa ser compatível com .25-.05=.20
        self.assertEqual(node.garra_pub.sent[-1].data,0.)
        node.t=7.4;node.control();self.assertEqual(node.ombro_pub.sent[-1].data,1.5)
        node.t=9.5;node.control()
        self.assertEqual(node.robot_state,'done')
        self.assertTrue(node.sequencia_concluida)
        self.assertIsNone(node.captura_confirmada)
    def test_coleta_perda_alvo_nao_avanca(self):
        node=self.nova_coleta();node._alvo_atual=lambda:None
        node.robot_state='aproximar';node.control()
        self.assertEqual(node.twist.linear.x,0.)
        node.reset(.05);node.control()
        self.assertEqual(node.robot_state,'done')
        self.assertEqual(node.twist.linear.x,0.)
    def test_garra_comando_invalido_sem_publicacao(self):
        node=Node();garra.Garra.__init__(node)
        with self.assertRaises(ValueError):garra.Garra.controla_garra(node,'inexistente',False)
        self.assertEqual(node.garra_pub.sent,[])

if __name__=='__main__':
    suite=unittest.TestSuite([
        unittest.defaultTestLoader.loadTestsFromModule(sensores),
        unittest.defaultTestLoader.loadTestsFromTestCase(IntegracaoTest)])
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    sys.exit(not result.wasSuccessful())
