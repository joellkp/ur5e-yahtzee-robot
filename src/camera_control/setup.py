from glob import glob

from setuptools import find_packages, setup

package_name = 'camera_control'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LICENSE.Apache-2.0', 'THIRD_PARTY_NOTICES']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joell Preu',
    maintainer_email='76818464+joellkp@users.noreply.github.com',
    description='RealSense D415 image acquisition, QR24 calibration and dice detection.',
    license='Proprietary and Apache-2.0 (see THIRD_PARTY_NOTICES)',
    entry_points={'console_scripts': [
        'calibrate = camera_control.calibration:main',
        'detect_dice = camera_control.detection:main',
    ]},
)
