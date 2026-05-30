from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'radar_simulation'


def collect_model_data_files():
    data_files = []
    models_root = 'models'
    if not os.path.isdir(models_root):
        return data_files
    for model_name in os.listdir(models_root):
        model_dir = os.path.join(models_root, model_name)
        if os.path.isdir(model_dir):
            files = [
                os.path.join(model_dir, f)
                for f in os.listdir(model_dir)
                if os.path.isfile(os.path.join(model_dir, f))
            ]
            if files:
                dest = os.path.join('share', package_name, 'models', model_name)
                data_files.append((dest, files))
    return data_files


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ] + collect_model_data_files(),
    install_requires=['setuptools', 'pygame', 'numpy'],
    zip_safe=True,
    maintainer='Radar Sim Team',
    maintainer_email='user@example.com',
    description='ROS2 radar simulation with Alpha-Beta tracking',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'target_node = radar_simulation.target_node:main',
            'radar_node = radar_simulation.radar_node:main',
            'tracking_node = radar_simulation.tracking_node:main',
            'visualization_node = radar_simulation.visualization_node:main',
            'gazebo_sim_node = radar_simulation.gazebo_sim_node:main',
        ],
    },
)
