from setuptools import setup

setup(
    name="padlock",
    version="0.1.0",
    packages=["padlock"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/padlock"]),
        ("share/padlock", ["package.xml"]),
        ("share/padlock/launch", ["launch/camera.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="darunr1",
    maintainer_email="252211968+darunr1@users.noreply.github.com",
    description="Simulation-only PX4 precision landing and offline experiments.",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            "check_streams = padlock.check_streams:main",
            "sitl = padlock.sitl:main",
        ]
    },
)
