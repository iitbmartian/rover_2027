import subprocess

import check_file_size
import check_lfs_pointers
import contract_check
import pytest
from tree import write

pytestmark = pytest.mark.unit


@pytest.fixture
def checkout(tmp_path, monkeypatch):
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    for module in (check_file_size, check_lfs_pointers):
        monkeypatch.setattr(module, "REPO", tmp_path)
    return tmp_path


def test_a_file_over_the_limit_fails(checkout, monkeypatch):
    (checkout / "big.bin").write_bytes(b"x" * (check_file_size.LIMIT + 1))
    subprocess.run(["git", "-C", str(checkout), "add", "big.bin"], check=True)
    monkeypatch.setattr(check_file_size, "lfs_files", set)
    assert check_file_size.main() == 1
    monkeypatch.setattr(check_file_size, "lfs_files", lambda: {"big.bin"})
    assert check_file_size.main() == 0


def test_a_pointer_file_fails(checkout, monkeypatch):
    (checkout / "mesh.stl").write_bytes(check_lfs_pointers.MAGIC + b"\noid x\n")
    listed = subprocess.CompletedProcess([], 0, stdout="mesh.stl\n")
    monkeypatch.setattr(check_lfs_pointers.subprocess, "run", lambda *a, **k: listed)
    assert check_lfs_pointers.main() == 1


def test_the_contract_check_reads_services_and_actions(tmp_path, monkeypatch):
    monkeypatch.setattr(contract_check, "REPO", tmp_path)
    file = tmp_path / "src/g/demo/contract.yaml"
    write(
        tmp_path,
        {
            "src/g/demo/package.xml": "",
            "src/g/demo/contract.yaml": "package: demo\nstatus: active\nservices:\n"
            "  - {name: arm}\nactions:\n  - {name: /go, type: a/action/Go}\n",
        },
    )
    errors = " ".join(contract_check.check(file))
    assert "services entries need name and type" in errors
    assert "relative action name" in errors
    file.write_text("package: demo\nstatus: active\nservices:\n  - {name: arm, type: a/srv/B}\n")
    assert contract_check.check(file) == []
