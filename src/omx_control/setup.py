import os
from glob import glob
from setuptools import setup

package_name = 'omx_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- FIX: Use glob() to include ALL launch files ---
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        
        # --- FIX: Use glob() to include ALL config files ---
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='vigneshramakrishnan@iitgn.ac.in',
    description='OpenManipulator-X Custom Control',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tracker = omx_control.impedance_tracker:main',
            'gravity = omx_control.gravity_compensator:main',
            'linear = omx_control.linear_impedance_controller:main',
            'anisotropic = omx_control.anisotropic_impedance_tracker:main',
        ],
    },
)