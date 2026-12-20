"""The files of the biobox driver.

The driver's values come from configs/bio/nodes/biobox_driver.yaml, and its topic and service names
from configs/bio/names.yaml, both found through ConfigFiles of rover_configs. The board's link is
configs/bio/biobox.yaml, read by BoardFile of rover_configs. Used by the node, the launch file and
the tests.
"""

from rover_configs import ConfigFiles
from rover_node_kit.launch.names_file import NamesFile

PACKAGE = "rover_biobox"
NODE = "biobox_driver"
PARAMETERS_FILE = "bio/nodes/biobox_driver.yaml"  # below configs/
NAMES_FILE = "bio/names.yaml"  # below configs/


class PackageFiles:
    """The parameter file of the driver, and the names behind its placeholders.

    Example:
        node = BioboxDriverNode(cli_args=PackageFiles().cli_args())
    """

    def __init__(self, configs=None):
        self._configs = configs or ConfigFiles()

    def parameters(self):
        """The parameter files of the driver, as strings, in the order they load."""
        return [str(self._configs.path(PARAMETERS_FILE))]

    def remappings(self, renames=()):
        """(placeholder, exact name) pairs of the driver. renames: (exact, new) pairs of a host."""
        return NamesFile.remappings(self.names_path(), NODE, renames)

    def names_path(self):
        """configs/bio/names.yaml, from the installed share or the checkout."""
        return str(self._configs.path(NAMES_FILE))

    def cli_args(self):
        """ROS arguments that start the driver in this process with its file and names."""
        return NamesFile.cli_args(self.parameters(), self.remappings())

    @staticmethod
    def source():
        """Where a missing value of the driver is set, for the error that names it."""
        return f"configs/{PARAMETERS_FILE}"
