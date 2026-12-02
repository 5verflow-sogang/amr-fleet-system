from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_cctv_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='연우',
    maintainer_email='TODO@example.com',
    description='고정 카메라(CCTV) 사람 인식 → map 좌표 (혼잡도 입력)',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'cctv_node = amr_cctv_perception.cctv_node:main',
            'cctv_coverage = amr_cctv_perception.coverage_cli:main',
        ],
    },
)
