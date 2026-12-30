from glob import glob

from setuptools import setup

package_name = 'ur3e_moveit'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Huayu Zhang',
    maintainer_email='huayuzhang1528@users.noreply.github.com',
    description='MoveIt 2 plans the transit moves of the UR3e around obstacles.',
    license='MIT',
    entry_points={'console_scripts': [
        'compare_transits = ur3e_moveit.compare_transits:main',
        'sort_tools = ur3e_moveit.sort_tools:main',
    ]},
)
