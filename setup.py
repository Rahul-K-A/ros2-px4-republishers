from setuptools import find_packages, setup

package_name = 'px4_ros_republishers'

setup(
    name=package_name,
    version='0.0.0',
    packages= [package_name, package_name+".utils"],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rahul',
    maintainer_email='karahul209@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_republisher = px4_ros_republishers.odom_republisher:main',
        ],
    },
)
