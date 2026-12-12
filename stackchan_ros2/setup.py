from glob import glob

from setuptools import find_packages, setup

package_name = "stackchan_ros2"

setup(
    name=package_name,
    version="2.4.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="YusukeKato",
    maintainer_email="YusukeKato@users.noreply.github.com",
    description="PC-side ROS 2 nodes for StackChan (conversation with OpenAI and VOICEVOX)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "stackchan_talk = stackchan_ros2.talk:main",
        ],
    },
)
