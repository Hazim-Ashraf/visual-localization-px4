from setuptools import find_packages, setup
setup(name='uav_control', version='0.1.0', packages=find_packages(), install_requires=['setuptools'], zip_safe=True,
      data_files=[('share/ament_index/resource_index/packages', ['resource/uav_control']), ('share/uav_control', ['package.xml'])],
      entry_points={'console_scripts': [
          'keyboard_offboard = uav_control.keyboard_offboard:main',
          'autonomous_offboard = uav_control.autonomous_offboard:main',
      ]})
