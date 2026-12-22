"""Who takes part in a sync over the primary computer, read from the computers of this laptop."""

from dataclasses import dataclass
from pathlib import Path

from .laptop import Settings
from .remote import Remote


@dataclass(frozen=True)
class SyncPlaces:
    """The settings, the primary and its copies, as LaptopSync and FileSend take them.

    Example:
        >>> SyncPlaces.of(repo, Profiles.of(repo).computers()).remote().head()
    """

    settings: Settings
    primary: dict  # {name, checkout}
    copies: list  # [{name, target, checkout}]
    target: str  # of the primary, for ssh

    @classmethod
    def of(cls, repo, computers):
        """ComputersError when the primary has no address."""
        settings = Settings.load(Path(repo) / "configs" / "stack" / "sync.yaml")
        primary = computers.reach(computers.primary)
        copies = [computers.get(name) for name in settings.copies if name != primary.name]
        return cls(
            settings,
            {"name": primary.name, "checkout": computers.checkout_on(primary.name)},
            [
                {"name": c.name, "target": c.target, "checkout": computers.checkout_on(c.name)}
                for c in copies
            ],
            primary.target,
        )

    def remote(self, ask=False) -> Remote:
        return Remote(self.target, ask=ask)
