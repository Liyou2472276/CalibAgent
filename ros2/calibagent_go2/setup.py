from setuptools import find_packages, setup

package_name = "calibagent_go2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/p8_bringup.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CalibAgent maintainers",
    maintainer_email="maintainers@calibagent.local",
    description="ROS 2 gateways for the CalibAgent P8 Go2 protocol",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "p8_runner_node = calibagent_go2.runner_node:main",
            "p8_static_live_probe = calibagent_go2.static_live_probe:main",
            "p8_unitree_state_adapter = calibagent_go2.unitree_state_adapter:main",
            ("p8_fast_lio_reference_adapter = calibagent_go2.fast_lio_reference_adapter:main"),
        ]
    },
)
