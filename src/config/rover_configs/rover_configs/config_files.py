"""Find a tuned YAML file of configs/ by its path below that folder.

The mobility and safety files are ROS parameter files, so this class only says where one is.
It imports only the loader's constants, so node code and `rover_node_kit` may use it.
"""

from pathlib import Path, PurePosixPath

from rover_configs.loader import PACKAGE, SOURCE_ROOT

_UNSET = object()


class ConfigFiles:
    """Where a file of configs/ is: the installed share first, then `checkout` (default: this tree).
    Example: `ConfigFiles().path("mobility/limits.yaml")` is a `Path` to the file.
    """

    def __init__(self, share=_UNSET, checkout=SOURCE_ROOT):
        self._share = self._installed_share() if share is _UNSET else share
        self._checkout = Path(checkout)

    def path(self, relative):
        """The file `relative` below configs/, from the share first, then the checkout.

        FileNotFoundError names the file and every folder looked in; ValueError when `relative` is
        absolute or leaves configs/.
        """
        parts = PurePosixPath(relative)
        if parts.is_absolute() or ".." in parts.parts:
            raise ValueError(f"{relative}: a path must stay inside configs/")
        roots = [Path(root) for root in (self._share, self._checkout) if root is not None]
        for root in roots:
            if (root / parts).is_file():
                return root / parts
        looked = ", ".join(str(root) for root in roots)
        raise FileNotFoundError(f"configs/{relative} not found in {looked}")

    @staticmethod
    def _installed_share():
        try:
            from ament_index_python.packages import get_package_share_directory

            return Path(get_package_share_directory(PACKAGE))
        except (ImportError, LookupError):
            return None
