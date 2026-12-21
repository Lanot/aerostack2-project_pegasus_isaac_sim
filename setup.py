from glob import glob

from setuptools import find_packages, setup

package_name = 'project_pegasus_isaac_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LICENSE']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', ['config/camera_rig_world.yaml']),
        ('share/' + package_name + '/config_ground_station', glob('config_ground_station/*.*')),
        ('share/' + package_name + '/models/pegasus_iris', [
            'models/pegasus_iris/pegasus_iris.sdf',
            'models/pegasus_iris/iris.dae'
        ]),
    ],
    scripts=glob('nodes/*.py'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project maintainer',
    maintainer_email='maintainer@example.com',
    description='Aerostack2 Pegasus simulator project.',
    license='BSD-3-Clause',
)
