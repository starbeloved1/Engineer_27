from glob import glob
from os.path import relpath
from pathlib import Path

from setuptools import find_packages, setup

model_dir = Path(__file__).resolve().parents[4] / 'model'
model_file = model_dir / 'pose_inference.pt'
model_metadata = model_dir / 'HKUST_openvino_metadata.yaml'

setup(
    name='pose_detector', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pose_detector']),
        ('share/pose_detector', ['package.xml', 'requirements.txt']),
        ('share/pose_detector/config', glob('config/*.yaml')),
        ('share/pose_detector/launch', glob('launch/*.launch.py')),
        ('share/pose_detector/model', [relpath(model_file), relpath(model_metadata)]),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Engineer 27 Team', maintainer_email='engineer27@example.com',
    description='科技核心 YOLO-Pose 关键点检测', license='MIT', tests_require=['pytest'],
    entry_points={'console_scripts': ['pose_detector_node = pose_detector.node:main']},
)
