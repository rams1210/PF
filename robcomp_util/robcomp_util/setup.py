# Para que serve: instalar o pacote e expor funções main como comandos ros2 run.
# Exercício relacionado: Módulo 2, atividade 3 - Criando um Pacote.
# [CORRIGIDO] Registro inclui os nós existentes e os wrappers desta revisão.
from setuptools import find_packages, setup

package_name = 'robcomp_util'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],  # ROS vai no package.xml, não no pip.
    zip_safe=True,
    maintainer='borg',
    maintainer_email='dpsoler09@gmail.com',
    description='Utilitários ROS 2 revisados e comentados para estudo',
    license='TODO: License declaration',  # Licença do original: confirmar com os autores.
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'test_odom = robcomp_util.test_odom:main',
        'test_laser = robcomp_util.test_laser:main',
        'andar = robcomp_util.andar:main',
        'controle_andar = robcomp_util.controle_andar:main',
        'goto = robcomp_util.goto:main',
        'gotocliente = robcomp_util.gotocliente:main',
        'base = robcomp_util.base:main',
        'base_action = robcomp_util.base_action:main',
        'base_control = robcomp_util.base_control:main',
        'controle_simples = robcomp_util.base_control_2:main',
        'publisher = robcomp_util.publisher:main',
        'subscriber = robcomp_util.subscriber:main',
        'image_subscriber = robcomp_util.image_subscriber:main',
        'seguelinha = robcomp_util.seguelinha:main',
        'pega_creeper = robcomp_util.pega_creeper:main',
        'amcl = robcomp_util.amcl:main',
    ]},
)
