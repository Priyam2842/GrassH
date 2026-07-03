from setuptools import find_packages, setup

package_name = 'diff_odom'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mero_1',
    maintainer_email='mero_1@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [ 'diff_odom_node = diff_odom.diff_odom_node:main',
        'odom_display = diff_odom.odom_display:main', 
        ],
    },
)
