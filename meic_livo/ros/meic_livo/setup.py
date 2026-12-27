from glob import glob

from setuptools import setup

setup(
    name="meic_livo",
    version="0.1.0",
    packages=["meic_livo"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/meic_livo"]),
        ("share/meic_livo", ["package.xml"]),
        ("share/meic_livo/launch", glob("launch/*.py")),
        ("share/meic_livo/config", glob("config/*.yaml")),
        ("share/meic_livo/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "debug_view = meic_livo.debug_view:main",
        "demo_inputs = meic_livo.demo_inputs:main",
        "mapper = meic_livo.mapper:main",
        "manual_tf = meic_livo.manual_tf:main",
        "capture = meic_livo.capture:main",
        "dataset = meic_livo.dataset:main",
        "autonomy = meic_livo.autonomy:main",
        "uart = meic_livo.uart:main",
        "stairs = meic_livo.route_node:stairs",
        "stairs_uart = meic_livo.route_node:stairs_uart",
        "traverse = meic_livo.route_node:traverse",
        "traverse_uart = meic_livo.route_node:traverse_uart",
        "ramp = meic_livo.ramp_node:main",
        "ramp_uart = meic_livo.ramp_node:live_main",
    ]},
)
