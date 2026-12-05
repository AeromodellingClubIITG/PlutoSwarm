from glob import glob

from setuptools import setup

setup(
    name="pluto_rc_interface",
    version="0.1.0",
    packages=["pluto_rc_interface"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/pluto_rc_interface"]),
                ("share/pluto_rc_interface", ["package.xml"]),
                ("share/pluto_rc_interface/resource", ["resource/pluto_logo.png"]),
                ("share/pluto_rc_interface/launch", glob("launch/*.py")),
                ("share/pluto_rc_interface/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 5624",
    maintainer_email="team5624@example.com",
    description="RC command generator / drone manager, position controller and pose-source interface "
                "for Pluto 1.2 (hardware-facing, no Gazebo dependency)",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "drone_manager = pluto_rc_interface.drone_manager:main",
        "pluto_gcs = pluto_rc_interface.gcs:main",
        "pluto_gcs_gui = pluto_rc_interface.gcs_gui:main",
        "pluto_pose = pluto_rc_interface.pose_monitor:main",
        "vl53l0x_tof = pluto_rc_interface.vl53l0x_tof:main",
    ]},
)
