from glob import glob

from setuptools import setup

package_name = "pluto_aruco"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.npz")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 5624",
    maintainer_email="team5624@example.com",
    description="Ceiling-camera ArUco pose estimation for the Pluto swarm",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "aruco_pose_estimator = pluto_aruco.aruco_pose_estimator:main",
            "aruco_accuracy = pluto_aruco.aruco_accuracy:main",
            "usb_capture = pluto_aruco.usb_capture:main",
        ],
    },
)
