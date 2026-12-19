"""The servo server of a LuckFox board: one TCP connection per request, whole degrees.

"<servo>,<angle>" moves and answers "OK". "<servo>,?" answers "OK <angle>", read back from the PWM
the board is driving. The server lives in the team's board provisioning repository.
"""

import socket


class BoardError(Exception):
    """The board did not do, or did not answer, what was asked."""


class ServoBoard:
    def __init__(self, address, port, timeout):
        self.address, self.port, self.timeout = address, port, timeout

    def _request(self, payload):
        try:
            with socket.create_connection((self.address, self.port), self.timeout) as connection:
                connection.sendall(payload.encode())
                answer = connection.recv(1024).decode(errors="replace").strip()
        except OSError as error:
            raise BoardError(f"board {self.address} does not answer: {error}") from error
        if not answer.startswith("OK"):
            raise BoardError(f"board {self.address} answered '{answer}'")
        return answer

    def angle(self, servo):
        """The angle in degrees the servo is held at."""
        answer = self._request(f"{servo},?")
        try:
            angle = int(answer.split()[1])
        except (IndexError, ValueError) as error:
            raise BoardError(f"board {self.address} reports no angle: '{answer}'") from error
        if not 0 <= angle <= 180:
            raise BoardError(f"board {self.address} reports {angle} degrees")
        return angle

    def move(self, servo, angle):
        self._request(f"{servo},{angle}")
