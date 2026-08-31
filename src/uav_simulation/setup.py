from setuptools import find_packages, setup
package_name = 'uav_simulation'
setup(name=package_name, version='0.1.0', packages=find_packages(), install_requires=['setuptools'], zip_safe=True,
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]), ('share/' + package_name, ['package.xml']), ('share/' + package_name + '/launch', ['launch/simulation.launch.py', 'launch/experiment.launch.py', 'launch/full_experiment.launch.py']), ('share/' + package_name + '/config', ['config/bridge.yaml'])],
      entry_points={'console_scripts': ['ground_truth_adapter = uav_simulation.ground_truth_adapter:main']})
