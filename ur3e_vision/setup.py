from glob import glob

from setuptools import setup

package_name = 'ur3e_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/models', glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Huayu Zhang',
    maintainer_email='huayuzhang1528@users.noreply.github.com',
    description='Finds surgical tools with an overhead camera and sorts them with the UR3e.',
    license='MIT',
    entry_points={'console_scripts': [
        'calibrate = ur3e_vision.calibrate:main',
        'random_trials = ur3e_vision.random_trials:main',
        'record_dataset = ur3e_vision.record_dataset:main',
        'sort_tools = ur3e_vision.sort_tools:main',
    ]},
)
