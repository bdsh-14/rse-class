from setuptools import setup

setup(
    name='a4_search',
    version='0.0.0',
    packages=['a4_search'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/a4_search']),
        ('share/a4_search', ['package.xml']),
        ('share/a4_search/launch', ['launch/search.launch.py', 'launch/office.launch.py']),
        ('share/a4_search/config', ['config/office_route.yaml',
                                       'config/found_route.yaml',
                                       'config/exhausted_route.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RSE course staff',
    maintainer_email='dave@unr.edu',
    description='A4 waypoint search starter',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'search_coordinator = a4_search.search_coordinator:main',
        'office_waypoint_coordinator = a4_search.office_waypoint_coordinator:main',
        'route_goal = a4_search.route_goal:main',
    ]},  # Add your node executables here.
)
