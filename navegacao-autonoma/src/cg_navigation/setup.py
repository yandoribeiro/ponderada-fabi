from setuptools import find_packages, setup

setup(
    name='cg_navigation',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/cg_navigation']),
        ('share/cg_navigation', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Culling Games contributors',
    maintainer_email='rodrigo.nicola0@gmail.com',
    description='Autonomous maze navigation and mapping',
    license='MIT',
    entry_points={'console_scripts': [
        'navigate = cg_navigation.ros_node:main',
        'offline_demo = cg_navigation.offline:main',
    ]},
)
