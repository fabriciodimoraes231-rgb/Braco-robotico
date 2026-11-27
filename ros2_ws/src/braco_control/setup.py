from setuptools import setup

package_name = "braco_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Manuel Fabricio Lima Moraes",
    maintainer_email="fabriciodimoraes231-rgb@users.noreply.github.com",
    description="Ponte de comando, CLI e calibração do braço robótico.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "command_bridge = braco_control.command_bridge:main",
            "move = braco_control.move:main",
            "calibrate = braco_control.calibrate:main",
        ],
    },
)
