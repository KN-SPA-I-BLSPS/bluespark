from setuptools import setup

package_name = "bluespark_telemetry"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    # zelos-sdk is installed from docker/pyproject.toml (no rosdep key).
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="jappa",
    maintainer_email="jappa414@gmail.com",
    description="Zelos tracing: tracing facade and ROS 2 to Zelos bridge node",
    license="TODO: License declaration",
    # colcon detects pytest from extras_require; newer setuptools ignores tests_require.
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "zelos_bridge_node = bluespark_telemetry.zelos_bridge_node:main",
        ],
    },
)
