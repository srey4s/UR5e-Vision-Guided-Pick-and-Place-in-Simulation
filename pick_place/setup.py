from setuptools import find_packages, setup

package_name = 'pick_place'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sreyas',
    maintainer_email='sreyas@todo.todo',
    description='UR5e shelf pick-and-place nodes',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'move_test = pick_place.move_test:main',
            'pregrasp_test = pick_place.pregrasp_test:main',
            'make_world = pick_place.make_world:main',
            'place_test = pick_place.place_test:main',
            'orchestrator = pick_place.orchestrator:main',
            'camera_check = pick_place.camera_check:main',
            'make_robot = pick_place.make_robot:main',
            'release_items = pick_place.release_items:main',
        ],
    },
)
