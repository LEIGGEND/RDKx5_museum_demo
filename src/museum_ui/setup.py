from setuptools import setup

package_name = 'museum_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/museum_ui.yaml']),
        ('share/' + package_name + '/launch', ['launch/museum_ui.launch.py']),
        ('share/' + package_name + '/pages', [
            'pages/index.html',
            'pages/health.html',
        ]),
        ('share/' + package_name + '/pages/images', [
            'pages/images/yuewang_goujian_sword_pic.png',
            'pages/images/sanxingdui_golden_head_pic.png',
            'pages/images/houmuwu_ding_pic.png',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='museum_team',
    maintainer_email='user@example.com',
    description='Museum guide touchscreen UI',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'museum_ui = museum_ui.museum_ui_node:main',
        ],
    },
)
