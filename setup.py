from setuptools import setup, find_packages
import os

from idis_drone import rail_follower_lqr

package_name = 'idis_drone'

data_files = [
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

# launch dosyaları
if os.path.isdir('launch'):
    data_files.append(
        (os.path.join('share', package_name, 'launch'),
         [os.path.join('launch', f) for f in os.listdir('launch') if f.endswith('.py')])
    )

# world dosyaları
if os.path.isdir('worlds'):
    data_files.append(
        (os.path.join('share', package_name, 'worlds'),
         [os.path.join('worlds', f) for f in os.listdir('worlds')])
    )

# model dosyaları → SADECE DOSYALAR
for root, _, files in os.walk('models'):
    if files:
        data_files.append(
            (
                os.path.join('share', package_name, root),
                [os.path.join(root, f) for f in files]
            )
        )

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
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
            "rail_segmentation = idis_drone.rail_segmentation:main",
            "save_video = idis_drone.save_video:main",
            "rail_follower_lqr = idis_drone.rail_follower_lqr:main",
            "rail_data_logger = idis_drone.rail_data_logger:main",
        ],
    },
)
