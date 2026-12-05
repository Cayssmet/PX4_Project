from glob import glob
import os

from setuptools import setup

package_name = "competition_g"

setup(
    name=package_name,
    version="0.3.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ljz",
    maintainer_email="ljz@example.com",
    description=(
        "2023 电赛 G 题任务层：G 题基本部分自主巡逻（5 行蛇形 + 返航降落）"
        "与自动 Offboard 实飞验证（hover / line / box，安全门控 + 人工熔断 "
        "+ 电子围栏）"
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "offboard_test_node = competition_g.offboard_test_node:main",
            "basic_mission_node = competition_g.basic_mission_node:main",
        ],
    },
)
