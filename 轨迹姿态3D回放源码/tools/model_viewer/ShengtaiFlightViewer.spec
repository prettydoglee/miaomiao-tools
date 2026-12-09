from pathlib import Path
from PyInstaller.utils.hooks import collect_submodules, copy_metadata

here = Path(SPECPATH)
icon = here / "ShengtaiFlightViewer.ico"
model = here.parents[1] / "src/FirmwarePlugin/PX4/model"
assets = [(str(file), "model") for pattern in ("*.qml", "*.mesh", "ground.png") for file in model.glob(pattern)]
assets.append((str(here / "ros_attitude.py"), "."))
assets.append((str(icon), "."))
for package in ("PySide6", "PySide6-Addons", "PySide6-Essentials", "shiboken6",
                "numpy", "pymavlink", "pyulog", "rosbags", "fastcrc", "lxml",
                "lz4", "ruamel.yaml", "typing_extensions", "zstandard"):
    assets.extend(copy_metadata(package))

a = Analysis(
    [str(here / "portable_main.py")],
    pathex=[str(here)],
    datas=assets,
    hiddenimports=[
        "PySide6.QtQuick", "pymavlink.dialects.v10.ardupilotmega",
        "pymavlink.dialects.v20.ardupilotmega",
    ] + collect_submodules("rosbags.typesys.stores") + collect_submodules("rosbags.serde"),
    hookspath=[str(here / "packaging_hooks")],
    excludes=["tkinter", "IPython", "pytest"],
)
exe = EXE(
    PYZ(a.pure), a.scripts, a.binaries, a.datas, [],
    name="轨迹姿态3D回放", icon=str(icon), console=False, upx=False,
)
