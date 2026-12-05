from setuptools import setup

package_name = "path_following"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/path_marker.launch.py"]),
        ("share/" + package_name + "/config", ["config/path_marker.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Wisconsin AUV",
    maintainer_email="wauv@example.com",
    description="Finds the orange RoboSub path marker in the bottom camera image and publishes its angle and position.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_marker_node = path_following.path_marker:main",
        ],
    },
)
