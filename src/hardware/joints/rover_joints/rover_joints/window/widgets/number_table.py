"""The table of the old and the new numbers."""

from rover_joints.window.qt import QtGui, QtWidgets
from rover_joints.window.session.number_rows import NumberRow

CHANGED = QtGui.QColor("#fff3bf")
HEADERS = ("motor", "value", "file now", "found")


class NumberTable(QtWidgets.QTableWidget):
    """Shows NumberRows, a changed value marked.

    Example:
        table.show_rows(session.rows.rows())
    """

    def __init__(self, parent=None):
        super().__init__(0, len(HEADERS), parent)
        self.setHorizontalHeaderLabels(HEADERS)
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.horizontalHeader().setStretchLastSection(True)
        self.verticalHeader().hide()

    def show_rows(self, rows):
        self.setRowCount(len(rows))
        for i, row in enumerate(rows):
            cells = (row.motor, row.key, NumberRow.text(row.old), NumberRow.text(row.new))
            for j, text in enumerate(cells):
                item = QtWidgets.QTableWidgetItem(text)
                if row.changed:
                    item.setBackground(CHANGED)
                self.setItem(i, j, item)
        self.resizeColumnsToContents()
