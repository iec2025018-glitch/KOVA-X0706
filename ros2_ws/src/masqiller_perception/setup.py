from glob import glob

from setuptools import setup

package_name = 'masqiller_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},   # colcon test runs test/ with pytest (was: unittest, 0 tests)
    zip_safe=True,
    maintainer='Masqiller team',
    maintainer_email='masqiller@example.com',
    description='Camera terrain classifier and felt-terrain logger for masqiller',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'terrain_node = masqiller_perception.terrain_node:main',
            'feel_logger = masqiller_perception.feel_logger:main',
            'object_safety = masqiller_perception.object_safety:main',
        ],
    },
)
