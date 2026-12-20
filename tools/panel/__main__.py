"""python -m panel [--demo] [--sim gazebo|unity] [--computer name]: open the panel."""

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
# the folders the panel imports from, added to the ROS paths instead of replacing them
for folder in (REPO / "tools", REPO / "tools" / "pi"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))


class PanelMain:
    """Reads the command line and runs the panel."""

    def arguments(self, argv):
        parser = argparse.ArgumentParser(prog="rover panel", description=__doc__)
        parser.add_argument("--demo", action="store_true", help="moving sample data, no rover")
        parser.add_argument("--sim", choices=("gazebo", "unity"), default="", help="a simulator")
        parser.add_argument("--computer", default="", help="the name of this computer")
        return parser.parse_args(argv)

    def run(self, argv) -> int:
        args = self.arguments(argv)
        from app.settings import Settings

        settings = Settings.load(REPO / "tools" / "config.yaml").panel
        from .app import PanelApp
        from .sounds import PanelSounds

        if args.demo:
            from .data.hub import FakeHub

            hub = FakeHub()
        else:
            from .data.rover_hub import RoverHub

            hub = RoverHub(REPO, args.sim, args.computer)
        try:
            domain = "demo" if args.demo else hub.snapshot().domain
            PanelApp(
                hub,
                theme=settings.theme,
                sounds=lambda bell: PanelSounds.of(REPO, bell, domain, hub.events.add),
            ).run()
        finally:
            hub.close()
        return 0


if __name__ == "__main__":
    sys.exit(PanelMain().run(sys.argv[1:]))
