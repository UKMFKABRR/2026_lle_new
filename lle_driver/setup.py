from setuptools import setup

package_name = 'lle_driver'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('lib/' + package_name, ['scripts/bag_to_csv.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UKMFKABRR',
    maintainer_email='noreply@example.com',
    description='Per-joint EPOS4 driver nodes (EPOS Command Library via ctypes) for the LLE.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_ros_wrapper = lle_driver.motor_ros_wrapper:main',
            'publish_joint_position = lle_driver.publish_joint_position:main',
            'publish_joint_trajectory = lle_driver.publish_joint_trajectory:main',
            'm_trajectory = lle_driver.m_trajectory:main',
        ],
    },
)
