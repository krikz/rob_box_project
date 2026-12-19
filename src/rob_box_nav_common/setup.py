from setuptools import find_packages, setup

package_name = "rob_box_nav_common"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="krikz",
    maintainer_email="kukoreken@rob-box.local",
    description="Navigation helpers shared by teleop, navigation tools and perception (moved out of rob_box_core, #4932)",
    license="MIT",
    tests_require=["pytest"],
)
