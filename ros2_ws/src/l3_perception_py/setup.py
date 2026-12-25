from setuptools import setup, find_packages

package_name = "l3_perception_py"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/pipeline.launch.py"]),
        ("share/" + package_name + "/config", ["config/diagnostic.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer='chehaoyi',
    maintainer_email='chehaoyi@todo.todo',
    description="AI Lab diagnostic RGB-D perception",
    license='Apache-2.0',
    entry_points={
        "console_scripts": [
            "rgbd_synchronizer = "
            "l3_perception_py.rgbd_synchronizer:main",
            "coordinate_transformer = "
            "l3_perception_py.coordinate_transformer:main",
            "rgbd_source = l3_perception_py.rgbd_source:main",
            "diagnostic_visualizer = l3_perception_py.diagnostic_visualizer:main",
            "diagnostic_monitor = l3_perception_py.diagnostic_monitor:main",
            "perception_node = "
            "l3_perception_py.perception_node:main",
        ],
    },
)
