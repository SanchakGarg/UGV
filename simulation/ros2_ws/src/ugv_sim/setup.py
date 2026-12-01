from glob import glob

from setuptools import setup

package_name = "ugv_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
        ("share/" + package_name + "/maps", glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Stereo-VSLAM + Nav2 navigation for the UGV simulated in Isaac Sim",
    license="MIT",
    entry_points={
        "console_scripts": [
            "oak_depth = ugv_sim.oak_depth:main",
            "go_to_goal = ugv_sim.go_to_goal:main",
            "rerun_bridge = ugv_sim.rerun_bridge:main",
        ],
    },
)
