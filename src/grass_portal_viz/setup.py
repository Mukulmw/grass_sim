from glob import glob

from setuptools import find_packages, setup

package_name = 'grass_portal_viz'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mukul',
    maintainer_email='mukulmw@gmail.com',
    description='RViz2 visualisation of the GRASS robot on a portal system',
    license='TODO',
    entry_points={
        'console_scripts': [
            'portal_demo = grass_portal_viz.portal_demo:main',
            'portal_control = grass_portal_viz.portal_control:main',
        ],
    },
)
