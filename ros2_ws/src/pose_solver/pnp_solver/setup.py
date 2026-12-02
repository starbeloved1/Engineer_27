from glob import glob
from setuptools import find_packages, setup

setup(
    name='pnp_solver', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pnp_solver']),
        ('share/pnp_solver', ['package.xml', 'README.md']),
        ('share/pnp_solver/config', glob('config/*.yaml')),
        ('share/pnp_solver/launch', glob('launch/*.launch.py')),
        ('share/pnp_solver/third_party', glob('third_party/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Engineer 27 Team', maintainer_email='engineer27@example.com',
    description='科技核心 PnP、有效性与包内 TF 转换', license='MIT', tests_require=['pytest'],
    entry_points={'console_scripts': ['pnp_solver_node = pnp_solver.node:main']},
)
