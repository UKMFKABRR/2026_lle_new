from setuptools import setup

package_name = 'lle_control'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UKMFKABRR',
    maintainer_email='noreply@example.com',
    description='Walking pattern generators and joint test commanders for the LLE.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'walker = lle_control.walker:main',
            'lle_walker = lle_control.lle_walker:main',
            'walker_demo = lle_control.walker_demo:main',
            'joint_commander = lle_control.joint_commander:main',
        ],
    },
)
