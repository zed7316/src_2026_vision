from setuptools import find_packages, setup

package_name = 'qrcode_1080p_720p'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros2-racing',
    maintainer_email='racing@example.com',
    description='QR code recognition with YOLO-guided ROI cropping using pyzbar',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'qrcode_1080p_720p = qrcode_1080p_720p.qrcode_1080p_720p:main'
        ],
    },
)