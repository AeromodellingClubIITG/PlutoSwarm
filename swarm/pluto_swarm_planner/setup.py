from glob import glob
from setuptools import setup, find_packages

package_name = "pluto_swarm_planner"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 5624",
    maintainer_email="team5624@example.com",
    description="Swarm Trajectory Planner and Mission Orchestrator for Pluto 1.2 Nano-Quadcopters",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "swarm_mission_node = pluto_swarm_planner.swarm_mission_node:main",
            "safety_monitor = pluto_swarm_planner.safety_monitor:main",
            "standalone_benchmark = pluto_swarm_planner.standalone_benchmark:main",
            "orbit_mission_node = pluto_swarm_planner.orbit_mission_node:main",
        ],
    },
)
