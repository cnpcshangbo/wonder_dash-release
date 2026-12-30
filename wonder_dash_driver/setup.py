from setuptools import find_packages, setup

package_name = 'wonder_dash_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LICENSE-MIT']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Bo Shang',
    maintainer_email='cnpcshangbo@gmail.com',
    description='Unofficial ROS 2 driver for the Wonder Workshop Dash robot.',
    license='Apache-2.0 AND MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'dash_driver = wonder_dash_driver.node:main',
        ],
    },
)
