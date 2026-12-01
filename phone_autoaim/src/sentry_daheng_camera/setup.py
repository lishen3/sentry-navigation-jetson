from glob import glob
from setuptools import setup
setup(name='sentry_daheng_camera',version='0.3.0',packages=['sentry_daheng_camera'],
      data_files=[('share/ament_index/resource_index/packages',['resource/sentry_daheng_camera']),
                  ('share/sentry_daheng_camera',['package.xml']),
                  ('share/sentry_daheng_camera/launch',glob('launch/*.py')),
                  ('share/sentry_daheng_camera/config',glob('config/*.yaml'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='piaosen',maintainer_email='1742423870@qq.com',
      description='Daheng camera acquisition and calibration only.',license='Apache-2.0',
      entry_points={'console_scripts':['daheng_camera=sentry_daheng_camera.node:main',
                                      'daheng_probe=sentry_daheng_camera.backend:probe_main']})
