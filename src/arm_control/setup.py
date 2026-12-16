from setuptools import setup
package_name = 'arm_control'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': [
          'trajectory_publisher = arm_control.trajectory_publisher:main',
          'slider_gui = arm_control.slider_gui:main',
          'ball_grasp_manager = arm_control.ball_grasp_manager:main']})
