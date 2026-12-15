from setuptools import setup
import os
from glob import glob

package_name = 'CRHand_URDF_description'

setup(
    name=package_name,
    version='0.4.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Curious Robotics Inc.',
    maintainer_email='admin@curious-robotics.com',
    description='URDF description and simulation configuration for the Curious Robotics CR Hand.',
    license='Apache-2.0 (code); CC-BY-NC-4.0 with an additional permission for CR Hand owners (meshes/)',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cr_hand_coupling = CRHand_URDF_description.coupling_node:main',
        ],
    },
)
