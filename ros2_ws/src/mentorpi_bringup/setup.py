from setuptools import setup

name = 'mentorpi_bringup'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', ['launch/bench_check.launch.py']),
    ],
    install_requires=['setuptools'],
    maintainer='AAA',
    maintainer_email='aaa@example.com',
    description='Read-only inspection of the MentorPi command graph.',
    license='Unspecified',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['check_sources = mentorpi_bringup.check_sources:main']},
)
