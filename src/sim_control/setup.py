from glob import glob

from setuptools import find_packages, setup

package_name = 'sim_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'sim_control': ['templates/*'], 'sim_control.panel': ['tik.png']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/presets', glob('presets/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mehmet',
    maintainer_email='yldzemin@users.noreply.github.com',
    description='ITUAS simulasyon kontrol paneli, world olusturucu ve sensor bozucu node',
    license='MIT',
    tests_require=['pytest'],             # colcon test bununla pytest'i secer
    entry_points={
        'console_scripts': [
            'panel = sim_control.panel.app:main',
            'batch = sim_control.batch:main',
            'record = sim_control.recorder:main',
            'sensor_node = sim_control.sensors.node:main',
            'gui_camera = sim_control.gui_camera:main',
        ],
    },
)
