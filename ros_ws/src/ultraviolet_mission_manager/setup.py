from glob import glob
from setuptools import find_packages
from setuptools import setup


package_name = "ultraviolet_mission_manager"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name, ["LICENSE", "THIRD_PARTY_NOTICES.md"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Safal Ghimire",
    maintainer_email="safal.ghimire@nyu.edu",
    description="Safe referee-state policy for the Team Ultraviolet sentry.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_mission_graph = ultraviolet_mission_manager.graph_check:main",
            "mission_manager = ultraviolet_mission_manager.mission_manager:main",
        ],
    },
)
