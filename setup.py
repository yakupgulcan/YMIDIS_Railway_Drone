from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'idis_drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Launch dosyaları
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),

        # World dosyaları
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),

        # Model dosyaları (alt klasörlerle beraber)
        (os.path.join('share', package_name, 'models'), glob('models/**/*', recursive=True)),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yakup22',
    maintainer_email='yakupgulcan5@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "save_frames = idis_drone.save_frames:main",
            "show_camera = idis_drone.show_camera:main",
            "two_meter_forward = idis_drone.two_meter_forward:main",
            "zehphyr_roll_pitch = idis_drone.zehphyr_roll_pitch:main",
            "custom_gcs = idis_drone.custom_gcs:main",
            
        ],
    },
)