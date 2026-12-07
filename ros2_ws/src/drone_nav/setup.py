from glob import glob

from setuptools import find_packages, setup

package_name = "drone_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aluno",
    maintainer_email="aluno@example.com",
    description="Drone com planejamento 3D e desvio de obstaculos",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "planner_node = drone_nav.planner_node:main",
            "drone_sim_node = drone_nav.drone_sim_node:main",
            "scene_markers_node = drone_nav.scene_markers_node:main",
            "drone_camera_node = drone_nav.drone_camera_node:main",
            "obstacle_launcher_node = drone_nav.obstacle_launcher_node:main",
            "thrower_node = drone_nav.thrower_node:main",
            "swarm_node = drone_nav.swarm_node:main",
        ],
    },
)
