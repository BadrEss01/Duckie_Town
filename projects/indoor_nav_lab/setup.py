from setuptools import setup,find_packages
setup(name='indoor_nav_lab',version='0.1.0',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/indoor_nav_lab']),
                  ('share/indoor_nav_lab',['package.xml'])],
      install_requires=['setuptools'],zip_safe=True,
      description='Educational indoor occupancy-grid planning and fault tests',
      license='UNLICENSED',
      entry_points={'console_scripts':['planner=indoor_nav_lab.ros_node:main',
                                       'benchmark=indoor_nav_lab.benchmark:main']})
