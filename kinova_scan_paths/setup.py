from glob import glob

from setuptools import setup

package_name = "kinova_scan_paths"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/paths", glob("config/paths/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/sim/worlds", glob("sim/worlds/*")),
        ("share/" + package_name + "/sim/urdf", glob("sim/urdf/*")),
        ("share/" + package_name + "/sim/config", glob("sim/config/*")),
        ("share/" + package_name + "/sim/textures", glob("sim/textures/*.png")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kuo Yang",
    maintainer_email="Blacksmith556@users.noreply.github.com",
    description="Wrist-camera scan path design and execution for the Kinova Gen3 Lite",
    license="MIT",
    entry_points={
        "console_scripts": [
            "scan_executor = kinova_scan_paths.scan_executor:main",
            "grasp_executor = kinova_scan_paths.grasp_executor:main",
            "grasp_from_cups = kinova_scan_paths.grasp_from_cups:main",
        ],
    },
)
