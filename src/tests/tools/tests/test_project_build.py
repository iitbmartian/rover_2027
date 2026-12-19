from types import SimpleNamespace

import project_build
import pytest
from project_build import Esp32Build, HostTests, ImportedProject, ProjectRunner, Stm32Build
from tree import write

pytestmark = pytest.mark.unit


def cube(root, name="Node", linker="STM32F401CCUX_FLASH.ld", tests=None):
    files = {
        f"{name}/Core/Src/main.c": "int main(void){return 0;}\n",
        f"{name}/Core/Src/steer_filter.c": "\n",
        f"{name}/Core/Inc/main.h": "\n",
        f"{name}/Core/Startup/startup_stm32f401ccux.s": "\n",
        f"{name}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c": "\n",
        f"{name}/Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h": "\n",
        f"{name}/Drivers/CMSIS/Include/core_cm4.h": "\n",
    }
    if linker:
        files[f"{name}/{linker}"] = "\n"
    for test in tests or []:
        files[f"{name}/{test}"] = "int main(void){return 0;}\n"
    write(root, files)
    return root / name


class FakeRunner:
    def __init__(self, failing=(), warnings=0, failing_binary=None):
        self.calls = []
        self.failing = failing
        self.warnings = warnings
        self.failing_binary = failing_binary

    def __call__(self, command):
        self.calls.append(command)
        bad = any(word in " ".join(map(str, command)) for word in self.failing)
        ran = len(command) == 1 and file_name(command[0]) == self.failing_binary
        stderr = "x.c:1: warning: unused\n" * self.warnings
        if bad or ran:
            stderr += "boom\n"
        return SimpleNamespace(returncode=1 if bad or ran else 0, stdout="", stderr=stderr)


def every_tool(monkeypatch):
    monkeypatch.setattr(project_build.shutil, "which", lambda tool: f"/usr/bin/{tool}")


def test_stm32_build_reads_the_cubemx_layout(tmp_path):
    build = Stm32Build.of_folder(cube(tmp_path))
    assert build.define == "STM32F401xC"
    names = ["main.c", "steer_filter.c", "stm32f4xx_hal.c", "startup_stm32f401ccux.s"]
    assert [p.name for p in build.sources] == names
    assert [p.name for p in build.includes] == ["Inc", "Inc", "Include"]


@pytest.mark.parametrize(
    "linker,define",
    [
        ("STM32F401CCUX_FLASH.ld", "STM32F401xC"),
        ("STM32F401CEUX_FLASH.ld", "STM32F401xE"),
        ("STM32F411CEUX_FLASH.ld", "STM32F411xE"),
        ("STM32F446RETX_FLASH.ld", "STM32F446xx"),
    ],
)
def test_each_part_gives_its_own_define(tmp_path, linker, define):
    assert Stm32Build.of_folder(cube(tmp_path, linker=linker)).define == define


def test_an_unknown_part_names_the_linker_file(tmp_path):
    with pytest.raises(ValueError, match=r"STM32H743ZITX_FLASH\.ld"):
        Stm32Build.of_folder(cube(tmp_path, linker="STM32H743ZITX_FLASH.ld"))


def test_a_missing_flash_linker_script_is_a_clear_error(tmp_path):
    with pytest.raises(ValueError, match=r"_FLASH\.ld"):
        Stm32Build.of_folder(cube(tmp_path, linker=None))


def test_stm32_commands_compile_each_source_then_link(tmp_path):
    out = tmp_path / "out"
    commands = Stm32Build.of_folder(cube(tmp_path)).commands(out)
    assert len(commands) == 5
    assert commands[0][0] == "arm-none-eabi-gcc"
    assert "-DSTM32F401xC" in commands[0] and "-c" in commands[0]
    assert commands[0][-1] == str(out / "0_main.o")
    assert "assembler-with-cpp" in commands[3]
    link = commands[-1]
    assert any(arg.startswith("-T") and arg.endswith("STM32F401CCUX_FLASH.ld") for arg in link)
    assert str(out / "3_startup_stm32f401ccux.o") in link
    assert link[-1] == str(out / "Node.elf")
    assert "-Werror" not in " ".join(" ".join(c) for c in commands)
    assert all("--specs=nano.specs" in c for c in commands)


def test_a_host_test_pairs_with_its_module_source(tmp_path):
    folder = cube(tmp_path, tests=["steer_filter_host_test.c", "ekf_math_offline_test.c"])
    commands = HostTests.of_folder(folder).commands(tmp_path / "out")
    built = {file_name(c[-1]): c for c in commands if c[0] == "gcc"}
    assert str(folder / "Core" / "Src" / "steer_filter.c") in built["steer_filter_host_test"]
    alone = built["ekf_math_offline_test"]
    assert not any(arg.endswith("ekf_math.c") for arg in alone)
    assert [str(tmp_path / "out" / "ekf_math_offline_test")] in commands


def file_name(text):
    return text.replace("\\", "/").rsplit("/", 1)[-1]


def test_esp32_build_uses_the_devkit_and_the_huge_app_partition(tmp_path):
    # power_box.ino: Wi-Fi and BLE do not fit the default 1.2 MB partition
    (command,) = Esp32Build(tmp_path / "power_box").commands(tmp_path / "out")
    assert command[:4] == ["arduino-cli", "compile", "--fqbn", "esp32:esp32:esp32doit-devkit-v1"]
    assert "build.partitions=huge_app" in command
    assert "upload.maximum_size=3145728" in command
    assert command[-1] == str(tmp_path / "power_box")


def test_all_selects_listed_folders_that_still_exist(tmp_path):
    listed = {"firmware/stm32/imported.txt": "# note\nA\nGone\n", "firmware/stm32/A/x.c": ""}
    write(tmp_path, listed)
    found = ImportedProject.of_repository(tmp_path, "all")
    assert found == [ImportedProject("stm32", tmp_path / "firmware" / "stm32" / "A")]


def test_named_projects_are_selected_and_missing_ones_skipped(tmp_path):
    write(tmp_path, {"firmware/esp32/power_box/a.ino": ""})
    found = ImportedProject.of_repository(tmp_path, "esp32/power_box stm32/Gone")
    assert found == [ImportedProject("esp32", tmp_path / "firmware" / "esp32" / "power_box")]


def run_one(tmp_path, monkeypatch, runner, **cube_args):
    every_tool(monkeypatch)
    folder = cube(tmp_path / "firmware" / "stm32", **cube_args)
    return ProjectRunner(runner, tmp_path / "out").run([ImportedProject("stm32", folder)])


def run_folder(tmp_path, folder, chip="stm32"):
    return ProjectRunner(FakeRunner(), tmp_path / "out").run([ImportedProject(chip, folder)])


def test_a_clean_build_passes(tmp_path, monkeypatch, capsys):
    assert run_one(tmp_path, monkeypatch, FakeRunner()) == 0
    assert "| stm32/Node |" in capsys.readouterr().out


def test_a_build_error_fails_and_stops_the_project(tmp_path, monkeypatch, capsys):
    runner = FakeRunner(failing=("main.c",))
    assert run_one(tmp_path, monkeypatch, runner) == 1
    assert len(runner.calls) == 1
    assert "boom" in capsys.readouterr().out


def test_a_failing_host_test_fails(tmp_path, monkeypatch):
    runner = FakeRunner(failing_binary="steer_filter_host_test")
    assert run_one(tmp_path, monkeypatch, runner, tests=["steer_filter_host_test.c"]) == 1


def test_warnings_alone_pass_and_are_counted(tmp_path, monkeypatch, capsys):
    assert run_one(tmp_path, monkeypatch, FakeRunner(warnings=2)) == 0
    assert "| 10 |" in capsys.readouterr().out


def test_a_missing_compiler_fails_when_the_build_is_required(tmp_path, monkeypatch):
    monkeypatch.setattr(project_build.shutil, "which", lambda tool: None)
    monkeypatch.setenv("BOARD_BUILD_REQUIRED", "1")
    folder = cube(tmp_path)
    assert run_folder(tmp_path, folder) == 1


def test_a_missing_compiler_is_not_a_failure_locally(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(project_build.shutil, "which", lambda tool: None)
    monkeypatch.delenv("BOARD_BUILD_REQUIRED", raising=False)
    folder = cube(tmp_path)
    assert run_folder(tmp_path, folder) == 0
    assert "skipped: no arm-none-eabi-gcc" in capsys.readouterr().out


@pytest.mark.parametrize("linker", ["STM32H743ZITX_FLASH.ld", None])
def test_a_project_that_cannot_be_read_is_a_failed_row(tmp_path, monkeypatch, capsys, linker):
    assert run_one(tmp_path, monkeypatch, FakeRunner(), linker=linker) == 1
    out = capsys.readouterr().out
    assert "| stm32/Node | error |" in out and "::error title=stm32/Node::" in out


def test_a_failure_gives_one_annotation_and_the_log_below_it(tmp_path, monkeypatch, capsys):
    runner = FakeRunner(failing=("main.c",), warnings=40)
    assert run_one(tmp_path, monkeypatch, runner) == 1
    assert capsys.readouterr().out.count("::error") == 1


def test_another_chip_is_a_failure(tmp_path, monkeypatch):
    every_tool(monkeypatch)
    assert run_folder(tmp_path, tmp_path, "avr") == 1


def test_nothing_selected_says_so(tmp_path, capsys):
    assert ProjectRunner(FakeRunner(), tmp_path / "out").run([]) == 0
    assert "firmware projects: none selected" in capsys.readouterr().out
