from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3_mujoco'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    # data_files: archivos que no son Python y que colcon copia a install/share/<paquete>.
    # Los modelos se generan con tools/generar_modelo.py (uno por carpeta: models/ur3, models/ur3e).
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ] + [
        ('share/' + package_name + '/' + d, glob(d + '/*.*'))
        for d in sorted(glob('models/*') + glob('models/*/assets'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jj',
    maintainer_email='petrelec11@gmail.com',
    description='Modelo MuJoCo del UR3 / UR3e generado desde la descripción oficial de Universal Robots',
    license='MIT',
    entry_points={
        'console_scripts': [
            'visor = ur3_mujoco.visor:main',
            'mover = ur3_mujoco.mover:main',
        ],
    },
)
