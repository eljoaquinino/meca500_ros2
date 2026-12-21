from setuptools import find_packages, setup

package_name = 'meca500_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Register the package in the ament index so ROS tools can find it.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/driver.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joaquín A. Gómez',
    maintainer_email='eljoaquinino@gmail.com',
    description='Python FollowJointTrajectory driver for the Meca500 real-time simulation.',
    license='BSD-3-Clause',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': ['driver_node = meca500_driver.node:main']},
)
