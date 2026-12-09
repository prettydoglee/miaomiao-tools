"""Ship the QML modules used by the viewer, its file dialog and Windows controls."""
from pathlib import Path

from PyInstaller.utils.hooks.qt import add_qt6_dependencies, pyside6_library_info


def viewer_module(entry):
    path = Path(entry[1]).relative_to(Path(pyside6_library_info.qt_rel_dir) / "qml")
    if not path.parts:
        return False
    module, *parts = path.parts
    if module in {"QtCore", "QtQml"}:
        return True
    if module == "Qt":
        return parts[:2] in (["labs", "folderlistmodel"], ["labs", "platform"])
    if module == "QtQuick3D":
        return not parts or parts[0] in {"Helpers", "Effects", "AssetUtils"}
    return module == "QtQuick" and (not parts or parts[0] in {
        "Controls", "Dialogs", "Effects", "Layouts", "NativeStyle", "Shapes", "Templates", "Window",
    })


hiddenimports, binaries, datas = add_qt6_dependencies(__file__)
qml_binaries, qml_data = pyside6_library_info.collect_qtqml_files()
binaries += list(filter(viewer_module, qml_binaries))
datas += list(filter(viewer_module, qml_data))
