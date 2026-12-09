import contextlib
import sys
from pathlib import Path

from generate_parameter_library_py.generate_python_module import run
from setuptools import setup

package_name = "agimus_controller_ros"

# Generate the parameter modules next to their YAML, inside the package:
# the one place imported by every install mode, including colcon's
# --symlink-install (which symlinks this directory from the source tree).
# They are ignored by git.
package_dir = Path(__file__).parent / package_name
# run() prints to stdout, which colcon parses to introspect this file.
with contextlib.redirect_stdout(sys.stderr):
    for module_name in (
        "agimus_controller_parameters",
        "trajectory_weights_parameters",
    ):
        run(
            str(package_dir / f"{module_name}.py"),
            str(package_dir / f"{module_name}.yaml"),
        )

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    package_dir={},
    install_requires=[
        "agimus_controller",
        "setuptools",
        "generate_parameter_library_py",
    ],
    zip_safe=True,
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    maintainer="Guilhem Saurel",
    maintainer_email="gsaurel@laas.fr",
    description="ROS2 agimus_controller package",
    license="BSD-2-Clause",
    entry_points={
        "console_scripts": [
            "simple_trajectory_publisher = agimus_controller_ros.simple_trajectory_publisher:main",
            "agimus_controller_node = agimus_controller_ros.agimus_controller:main",
            "mpc_debugger_node = agimus_controller_ros.mpc_debugger_node:main",
            "mpc_plot_node = agimus_controller_ros.mpc_plot_node:main",
        ],
    },
    extras_require={
        "test": ["pytest"],
    },
)
