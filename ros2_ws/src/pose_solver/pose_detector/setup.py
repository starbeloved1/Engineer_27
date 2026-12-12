from glob import glob

from setuptools import find_packages, setup


setup(
    name='pose_detector', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pose_detector']),
        ('share/pose_detector', ['package.xml', 'requirements.txt']),
        ('share/pose_detector/config', glob('config/*.yaml')),
        ('share/pose_detector/launch', glob('launch/*.launch.py')),
        ('share/pose_detector/model', ['resource/pose_inference.pt', 'resource/HKUST_openvino_metadata.yaml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Engineer 27 Team', maintainer_email='engineer27@example.com',
    description='科技核心 YOLO-Pose 关键点检测', license='MIT', tests_require=['pytest'],
    entry_points={'console_scripts': ['pose_detector_node = pose_detector.node:main']},
)
