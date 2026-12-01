from setuptools import setup
package_name = 'delivery_robot_nav_curve_guard'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                ('share/'+package_name, ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robot Maintainer',
    maintainer_email='robot@example.invalid',
    description='Bounded Nav-only curvature guard, upstream of Nav2 smoother and collision monitor',
    license='Apache-2.0',
    entry_points={'console_scripts': ['nav_curve_guard = delivery_robot_nav_curve_guard.node:main']},
)
