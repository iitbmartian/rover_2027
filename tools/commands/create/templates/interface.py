"""A message package."""

from .base import Template, write


class InterfaceTemplate(Template):
    summary = "messages"

    def _tools(self) -> str:
        return (
            "  <buildtool_depend>ament_cmake</buildtool_depend>\n"
            "  <buildtool_depend>rosidl_default_generators</buildtool_depend>\n"
            "  <exec_depend>rosidl_default_runtime</exec_depend>\n"
            "  <member_of_group>rosidl_interface_packages</member_of_group>\n"
        )

    def files(self):
        name, folder = self._spec.name, self._spec.folder
        write(
            folder / "CMakeLists.txt",
            f"""
cmake_minimum_required(VERSION 3.8)
project({name})
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# One message per file, kept sorted, so two people adding messages do not conflict.
file(GLOB MSG_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} msg/*.msg)
file(GLOB SRV_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} srv/*.srv)
file(GLOB ACTION_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} action/*.action)
rosidl_generate_interfaces(${{PROJECT_NAME}} ${{MSG_FILES}} ${{SRV_FILES}} ${{ACTION_FILES}})
ament_package()
""",
        )
        write(
            folder / "msg" / "Example.msg",
            "# Replace with a real message. Messages that use other packages need DEPENDENCIES in CMakeLists.\nfloat64 value\n",
        )
        write(
            self._spec.unit / "test_messages.py",
            f"""
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from {name}.msg import Example

pytestmark = pytest.mark.unit


def test_default_message_is_zero():
    assert Example().value == 0.0


def test_round_trip_keeps_values():
    sent = Example(value=0.25)
    assert deserialize_message(serialize_message(sent), Example).value == 0.25
""",
        )
