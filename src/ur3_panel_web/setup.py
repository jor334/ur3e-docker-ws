from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3_panel_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    # data_files: archivos que no son Python y que colcon copia a install/share/<paquete>
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jj',
    maintainer_email='petrelec11@gmail.com',
    description='Panel web para probar el brazo UR, igual en simulación y con el robot real',
    license='MIT',
    entry_points={
        'console_scripts': [
            'panel = ur3_panel_web.panel:main',
        ],
    },
)
