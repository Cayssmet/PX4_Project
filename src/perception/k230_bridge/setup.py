from glob import glob
import os

from setuptools import setup

package_name = "k230_bridge"

setup(
    name=package_name,
    version="2.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Cayssmet",
    maintainer_email="calxn29@qq.com",
    description=(
        "k230_bridge v4：树莓派 ↔ K230 视觉链路（变长帧 + CRC16，"
        "串口/TCP 双传输，投放双确认，离线 mock）"
    ),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge = k230_bridge.bridge_node:main",
            "k230_mock = k230_bridge.k230_mock:main",
        ],
    },
)
