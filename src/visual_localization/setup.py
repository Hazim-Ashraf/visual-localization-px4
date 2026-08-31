from setuptools import find_packages, setup

package_name = 'visual_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/evaluator.yaml']),
    ],
    install_requires=['setuptools'],
    # colcon test derives its pytest-vs-unittest choice from this literal setup()
    # call (not from package.xml); without it, colcon test silently runs plain
    # unittest discovery, which finds these pytest-style tests but collects none.
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Visual Localization PX4',
    maintainer_email='maintainer@example.com',
    description='Pose alignment and ground-truth evaluation for visual localization.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pose_evaluator = visual_localization.pose_evaluator:main',
            'trajectory_recorder = visual_localization.trajectory_recorder:main',
            'offline_evaluator = visual_localization.offline_evaluator:main',
        ],
    },
)
