from setuptools import find_packages, setup
import os
from glob import glob

package_name = "turtle_draw"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "data"), glob("data/*.npy")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="vono",
    maintainer_email="vono@example.com",
    description="Pacote ROS 2 para desenhar contornos no turtlesim.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "turtle_draw_node = turtle_draw.turtle_draw_node:main",
        ],
    },
)
