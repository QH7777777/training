from setuptools import setup
setup(name='patrol_node', version='1.0.0', packages=['patrol_node'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/patrol_node']),
                  ('share/patrol_node', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='祁靖博', maintainer_email='noreply@example.invalid',
      description='Configurable Nav2 patrol with verified action results', license='MIT',
      entry_points={'console_scripts': ['patrol = patrol_node.patrol:main']})
