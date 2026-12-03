from setuptools import find_packages, setup

name = "ugv_ground_station"
setup(name=name, version="0.1.0", packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + name]),
                  ("share/" + name, ["package.xml"])],
      install_requires=["setuptools", "PySide6>=6.5,<7", "pyqtgraph>=0.13,<0.15",
                        "matplotlib>=3.6,<4", "numpy"],
      tests_require=["pytest"],
      entry_points={"console_scripts": [
          "ground_station = ugv_ground_station.main:main",
      ]})
