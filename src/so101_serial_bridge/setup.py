from setuptools import setup
import os
from glob import glob


package_name = "so101_serial_bridge"


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [os.path.join("resource", package_name)],
        ),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO",
    maintainer_email="TODO@email.com",
    description="Bridge /joint_states to SO101 servo serial protocol.",
    license="BSD",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "joint_state_to_serial = so101_serial_bridge.joint_state_to_serial:main",
        ],
    },
)
