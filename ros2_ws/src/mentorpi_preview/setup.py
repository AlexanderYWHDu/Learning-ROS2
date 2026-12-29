from setuptools import setup

name = 'mentorpi_preview'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', ['launch/preview.launch.py']),
    ],
    install_requires=['setuptools'],
    maintainer='AAA',
    maintainer_email='aaa@example.com',
    description='Read-only straight-line lidar stop preview for MentorPi.',
    license='Unspecified',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['stop_preview = mentorpi_preview.node:main']},
)
