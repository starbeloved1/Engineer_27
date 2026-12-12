from setuptools import setup

setup(name='vision_manager', version='0.1.0', packages=['vision_manager'],
      data_files=[
          ('share/ament_index/resource_index/packages', ['resource/vision_manager']),
          ('share/vision_manager', ['package.xml']),
          ('share/vision_manager/launch', ['launch/supervisor.launch.py']),
      ], entry_points={'console_scripts': [
          'vision_supervisor = vision_manager.supervisor:main']})
