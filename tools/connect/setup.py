"""`rover connect --setup`: asks for what git does not hold, then writes the files and the key."""

from dataclasses import replace

from stack.network import ComputersError


class ConnectSetup:
    """One run. Every question has the present value as its answer, so running again is safe.

    Example:
        >>> ConnectSetup(profiles, keys, waiter, out).run("pi")
        0
    """

    def __init__(self, profiles, keys, waiter, out, ask=input):
        self._profiles, self._keys, self._waiter = profiles, keys, waiter
        self._out, self._ask = out, ask

    def run(self, name="") -> int:
        """0 when every computer has the key; 1 when one is left for later."""
        self._profiles.take_over()
        own = self._profiles.own.read()
        computers = self._profiles.joined(own)
        if name:
            computers.get(name)
        own = replace(own, this=own.this or self._question("name of this computer", "laptop"))
        own = replace(own, network=self._network(own, computers))
        computers = self._profiles.joined(own)
        names = [name] if name else self._others(computers, own.this)
        for each in names:
            own = replace(own, computers={**own.computers, each: self._values(own, each)})
        computers = self._profiles.save(own)
        if self._keys.make():
            raise ComputersError("ssh-keygen made no key")
        self._profiles.ssh.write(computers)
        self._out.line(f"written: {self._profiles.own.path}, {self._profiles.ssh.path}")
        return max([self._install(computers, each) for each in names], default=0)

    @staticmethod
    def _others(computers, this) -> list:
        """Those with a number or an address, without this one."""
        known = [computers.get(n) for n in computers.names if n != this]
        return [c.name for c in known if c.number is not None or c.address]

    def _network(self, own, computers) -> str:
        """The default is read from an address that ends in the number of its computer."""
        default = own.network
        for name in () if default else computers.names:
            computer = computers.get(name)
            head, _, last = computer.address.rpartition(".")
            if computer.number is not None and last == str(computer.number):
                default = head
        return self._question("first three numbers of the rover network", default)

    def _values(self, own, name) -> dict:
        computers = self._profiles.joined(own)
        computer = computers.get(name)
        address = self._question(f"address of {name}", computer.address)
        values = self._profiles.with_address(own, name, address)
        values["user"] = self._question(f"user on {name}", computer.user)
        folder = self._question(f"folder of the repository on {name}", computers.checkout_on(name))
        values.pop("checkout", None)
        if folder != computers.checkout:
            values["checkout"] = folder
        return {key: value for key, value in values.items() if value}

    def _question(self, what, default="") -> str:
        try:
            return self._ask(f"{what}{f' [{default}]' if default else ''}: ").strip() or default
        except EOFError as error:
            raise ComputersError(
                "rover connect --setup asks questions: run it in a terminal"
            ) from error

    def _install(self, computers, name) -> int:
        computer = computers.reach(name)
        if not self._waiter.answers(computer.address):
            self._out.line(
                f"{name}: no answer, its key is not installed. Run this again when it is on"
            )
            return 1
        if self._keys.install(computer.target):
            self._out.error(
                f"{name}: the key was not installed", fix=f"rover connect --setup {name}"
            )
            return 1
        if self._keys.leave_name(computer.target, name):
            self._out.line(f"{name}: does not keep its name; on it, use --computer {name}")
        self._out.line(
            f"{name}: ready. rover connect {name}, or ssh {self._profiles.ssh.alias(name)}"
        )
        return 0
