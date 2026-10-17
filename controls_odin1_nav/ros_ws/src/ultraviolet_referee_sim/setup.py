from glob import glob
from setuptools import find_packages
from setuptools import setup


package_name = "ultraviolet_referee_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name, ["LICENSE"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Safal Ghimire",
    maintainer_email="safal.ghimire@nyu.edu",
    description="Explicit robotless RoboMaster referee-state scenarios.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_fake_referee_graph = ultraviolet_referee_sim.graph_check:main",
            "fake_referee = ultraviolet_referee_sim.fake_referee:main",
        ],
    },
)
