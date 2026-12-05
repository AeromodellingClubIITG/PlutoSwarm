from glob import glob

from setuptools import setup

setup(
    name="pluto_sim_tools",
    version="0.1.0",
    packages=["pluto_sim_tools"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/pluto_sim_tools"]),
                ("share/pluto_sim_tools", ["package.xml"]),
                ("share/pluto_sim_tools/config/noise", glob("config/noise/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 5624",
    maintainer_email="team5624@example.com",
    description="Simulation-only noise, link, evaluation and experiment tools for the Pluto swarm",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "wifi_link_sim = pluto_sim_tools.wifi_link_sim:main",
        "camera_link_sim = pluto_sim_tools.camera_link_sim:main",
        "formation_evaluator = pluto_sim_tools.formation_evaluator:main",
        "eval_plots = pluto_sim_tools.eval_plots:main",
        "run_experiments = pluto_sim_tools.run_experiments:main",
    ]},
)
