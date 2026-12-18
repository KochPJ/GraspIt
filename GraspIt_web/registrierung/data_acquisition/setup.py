from setuptools import find_packages, setup

package_name = 'data_acquisition'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'fastapi', 'uvicorn[standard]', 'python-multipart', 'numpy', 'matplotlib', 'opencv-python-headless'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'recorder = data_acquisition.recorder_node:main',
            'api_server = data_acquisition.api_server:main',
            'bag_to_npy = data_acquisition.bag_to_npy:main',
            'bag_visualize = data_acquisition.bag_visualize:main',
        ],
    },
)