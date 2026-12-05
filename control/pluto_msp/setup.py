from setuptools import setup

setup(
    name="pluto_msp",
    version="0.1.0",
    packages=["pluto_msp"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/pluto_msp"]),
                ("share/pluto_msp", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 5624",
    maintainer_email="team5624@example.com",
    description="MSP-over-TCP client for Pluto 1.2 / Magis V2",
    license="Apache-2.0",
    tests_require=["pytest"],
)
