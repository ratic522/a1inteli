from glob import glob
from setuptools import find_packages, setup


package_name = "rc_car_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*.pt")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="rokey",
    maintainer_email="rokey@example.com",
    description="YOLO11 RCcar/dummy detection with OAK-D depth distance.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "coordinate_scale_detector = "
            "rc_car_perception.coordinate_scale_detector:main",
            "homography_calibrator = "
            "rc_car_perception.homography_calibrator:main",
            "fixed_camera_homography_detector = "
            "rc_car_perception.fixed_camera_detector:main",
            "fixed_webcam_publisher = "
            "rc_car_perception.webcam_publisher:main",
            "rc_car_nav_goal = rc_car_perception.rc_car_nav_goal:main",
        ],
    },
)
