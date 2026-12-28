import subprocess
import sys
import zipfile

from conftest import ROOT


def run(*arguments):
    return subprocess.run([sys.executable, "-m", "stepforge", *map(str, arguments)], cwd=ROOT, capture_output=True, text=True)


def test_inspect_and_convert(tmp_path, demo_bytes):
    source = tmp_path / "arm.step"
    source.write_bytes(demo_bytes)
    out = run("inspect", source).stdout
    assert "14 parts, 7 links" in out and "diameter 20.0 mm through (0.0, 0.0, 425.0) mm" in out
    done = run("convert", source, "--distro", "jazzy", "--to", tmp_path / "out")
    assert done.returncode == 0 and "unconfirmed" in done.stdout
    names = zipfile.ZipFile(tmp_path / "out" / "robot_description_jazzy.zip").namelist()
    assert "robot_description/urdf/robot.urdf" in names


def test_bad_file_is_reported(tmp_path):
    (tmp_path / "x.step").write_text("nothing")
    result = run("inspect", tmp_path / "x.step")
    assert result.returncode == 2 and "not a STEP file" in result.stderr
