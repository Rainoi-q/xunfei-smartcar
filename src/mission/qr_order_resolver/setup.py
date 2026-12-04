from setuptools import setup

package_name = 'qr_order_resolver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/data', ['data/items.json']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SmartCar Team',
    maintainer_email='1830702190@qq.com',
    description='URL 二维码订单解析：扫码 → 查网站物品 → 映射加工点 → 下发任务',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'order_node = qr_order_resolver.order_node:main',
            'qr_item_server = qr_order_resolver.item_server:main',
        ],
    },
)
