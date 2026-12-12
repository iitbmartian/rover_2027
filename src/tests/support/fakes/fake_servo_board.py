"""A stand-in for the servo server of a LuckFox board, over real TCP on this machine."""

import socket
import threading


class FakeServoBoard:
    """Holds two angles and records every move. legacy=True is a board from before the angle
    query, silent=True one that accepts and never answers."""

    def __init__(self, angle=90, legacy=False, silent=False):
        self.angles = {1: angle, 2: angle}
        self.moves = []  # (servo, from, to)
        self.legacy, self.silent = legacy, silent
        self._open = []
        self._socket = socket.create_server(("127.0.0.1", 0))
        self._socket.settimeout(0.1)
        self.port = self._socket.getsockname()[1]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self):
        while not self._stop.is_set():
            try:
                connection, _ = self._socket.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            if self.silent:
                self._open.append(connection)
                continue
            with connection:
                connection.sendall(self._answer(connection.recv(1024).decode()).encode())

    def _answer(self, request):
        servo_text, argument = request.strip().split(",")
        servo = int(servo_text)
        if argument == "?" and not self.legacy:
            return f"OK {self.angles[servo]}\n"
        try:
            angle = int(argument)
        except ValueError:
            return "ERR parse\n"
        self.moves.append((servo, self.angles[servo], angle))
        self.angles[servo] = angle
        return "OK\n"

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        for connection in self._open:
            connection.close()
        self._socket.close()
