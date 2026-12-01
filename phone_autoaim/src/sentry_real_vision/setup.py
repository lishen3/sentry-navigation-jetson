from glob import glob
from setuptools import setup
setup(name='sentry_real_vision',version='0.4.1',packages=['sentry_real_vision'],
 data_files=[('share/ament_index/resource_index/packages',['resource/sentry_real_vision']),
 ('share/sentry_real_vision',['package.xml']),('share/sentry_real_vision/config',glob('config/*.yaml'))],
 install_requires=['setuptools'],zip_safe=True,maintainer='piaosen',maintainer_email='1742423870@qq.com',
 description='Real camera armor identification and PnP preview only.',license='Apache-2.0',
 entry_points={'console_scripts':['armor_view=sentry_real_vision.view:main']})
