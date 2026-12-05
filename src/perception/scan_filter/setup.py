from setuptools import setup

package_name = 'scan_filter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SmartCar Team',
    maintainer_email='1830702190@qq.com',
    description='雷达近距离回波过滤，给 nav2 costmap 用',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scan_filter_node = scan_filter.scan_filter_node:main',
        ],
    },
)
