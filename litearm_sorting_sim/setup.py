from glob import glob
from setuptools import find_packages, setup

package_name = "litearm_sorting_sim"

# scripts/generate_robot_asset.py is intentionally not installed: regenerating the
# committed robot assets needs litearm_dual_arm, litearm_description, and
# litegrip_description, so it stays a source-tree-only tool (see package.xml).

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "STARTER_README.md", "README.md", "README.zh-CN.md", "LICENSE"]),
        (f"share/{package_name}/configs", glob("configs/*")),
        (f"share/{package_name}/assets/meshes", glob("assets/meshes/*")),
        (f"share/{package_name}/assets/stickers", glob("assets/stickers/*")),
        (f"share/{package_name}/robots/litearm_litegrip", glob("robots/litearm_litegrip/*.urdf")),
        (f"share/{package_name}/robots/litearm_litegrip", glob("robots/litearm_litegrip/*.xml")),
        (f"share/{package_name}/robots/litearm_litegrip/meshes", glob("robots/litearm_litegrip/meshes/*.obj")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="litearm",
    maintainer_email="dev@example.com",
    description="LiteArm dual-arm visual sorting line MuJoCo simulation",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "run_sorting_demo = litearm_sorting_sim.cli:main",
            "check_sorting_mount = litearm_sorting_sim.check_mount:main",
            "preview_sorting_arena = litearm_sorting_sim.preview:main",
        ],
    },
)
