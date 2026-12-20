"""A slow step of a window, run off the screen's thread."""

from rover_joints.window.qt import QtCore


class Job(QtCore.QThread):
    """Runs `work()` once, which returns (ok, line), and says `done(ok, line)` when it is over. An
    error that escapes is shown as a failed step, never lost with the thread.

    Example:
        job = Job(session.sweep)
        job.done.connect(self.on_done)
        job.start()
    """

    done = (
        QtCore.pyqtSignal(bool, str) if hasattr(QtCore, "pyqtSignal") else QtCore.Signal(bool, str)
    )

    def __init__(self, work, parent=None):
        super().__init__(parent)
        self._work = work

    def run(self):
        try:
            ok, line = self._work()
        except Exception as error:  # a step must end in a line the person reads
            ok, line = False, f"{type(error).__name__}: {error}"
        self.done.emit(bool(ok), str(line))
