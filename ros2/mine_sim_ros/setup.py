from setuptools import find_packages, setup

package_name = "mine_sim_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/demo.launch.py"]),
    ],
    install_requires=["setuptools"],  # mine_sim itself is pip-installed (see ros2/README.md)
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "vehicle_sim_node = mine_sim_ros.vehicle_sim_node:main",
            "planner_node = mine_sim_ros.planner_node:main",
            "controller_node = mine_sim_ros.controller_node:main",
        ],
    },
)
