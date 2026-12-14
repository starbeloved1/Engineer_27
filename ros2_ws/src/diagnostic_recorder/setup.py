from setuptools import setup

name = 'diagnostic_recorder'
setup(name=name, version='0.1.0', packages=[name], data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + name]),
    ('share/' + name, ['package.xml']),
    ('share/' + name + '/config', ['config/diagnostic_recorder.yaml']),
], entry_points={'console_scripts': ['recorder = diagnostic_recorder.recorder:main']})
