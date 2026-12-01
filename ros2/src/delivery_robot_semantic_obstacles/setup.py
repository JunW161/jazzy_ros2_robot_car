from setuptools import setup
package_name='delivery_robot_semantic_obstacles'
setup(name=package_name,version='0.1.0',packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml'])],
      install_requires=['setuptools'],zip_safe=True,maintainer='robot_user',
      maintainer_email='robot@example.invalid',description='2D lidar semantic object clearance mask',
      license='Apache-2.0',entry_points={'console_scripts':['semantic_obstacle_node=delivery_robot_semantic_obstacles.node:main', 'nav_path_monitor=delivery_robot_semantic_obstacles.nav_path_monitor:main']})
