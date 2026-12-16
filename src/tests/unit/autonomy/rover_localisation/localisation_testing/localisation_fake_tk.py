"""Stand-ins for tkinter, so the tests of the window run without a display (CI has none).

The fakes keep what the window tells its widgets (texts, states, rows) and nothing else.
"""

from types import SimpleNamespace


class Variable:
    def __init__(self, master=None, value=None):
        self.value, self.callbacks = value, []

    def get(self):
        return self.value

    def set(self, value):
        self.value = value
        for callback in self.callbacks:
            callback()

    def trace_add(self, mode, callback):
        self.callbacks.append(lambda: callback("", "", mode))


class Widget:
    made = []

    def __init__(self, master=None, **options):
        self.options, self.bindings = dict(options), {}
        Widget.made.append(self)

    def config(self, **options):
        self.options.update(options)

    def cget(self, name):
        return self.options.get(name)

    def bind(self, event, callback):
        self.bindings[event] = callback

    def pack(self, **_):
        pass

    def grid(self, **_):
        pass

    def columnconfigure(self, *_, **__):
        pass


class Progressbar(Widget):
    def step(self, amount):
        self.options["value"] = self.options.get("value", 0) + amount


class Treeview(Widget):
    def __init__(self, master=None, **options):
        super().__init__(master, **options)
        self.rows = []

    def heading(self, *_, **__):
        pass

    def column(self, *_, **__):
        pass

    def insert(self, parent, index, values):
        self.rows.append(values)

    def get_children(self):
        return tuple(range(len(self.rows)))

    def delete(self, *items):
        self.rows = [row for number, row in enumerate(self.rows) if number not in items]


class Text(Widget):
    def __init__(self, master=None, **options):
        super().__init__(master, **options)
        self.text = ""

    def insert(self, index, text):
        self.text += text

    def delete(self, *_):
        pass

    def see(self, _):
        pass


class Window(Widget):
    def __init__(self):
        super().__init__()
        self.name, self.destroyed, self.scheduled, self.ran = "", False, [], False
        self.protocols = {}

    def title(self, text=None):
        if text is not None:
            self.name = text
        return self.name

    def minsize(self, *_):
        pass

    def protocol(self, name, callback):
        self.protocols[name] = callback

    def after(self, milliseconds, callback):
        self.scheduled.append((milliseconds, callback))

    def destroy(self):
        self.destroyed = True

    def mainloop(self):
        self.ran = True


class Dialogs:
    """messagebox and filedialog in one: what was shown, and the folder the user picks."""

    def __init__(self):
        self.shown, self.folder = [], ""

    def showerror(self, title, text):
        self.shown.append(("error", title, text))

    def showinfo(self, title, text):
        self.shown.append(("info", title, text))

    def askdirectory(self, **_):
        return self.folder


def install(monkeypatch, gui):
    """Replace what `gui` imports from tkinter; returns the dialogs."""
    Widget.made = []
    monkeypatch.setattr(
        gui, "tk", SimpleNamespace(BooleanVar=Variable, StringVar=Variable, Text=Text, Tk=Window)
    )
    widgets = dict.fromkeys(
        [
            "Frame",
            "Label",
            "LabelFrame",
            "Button",
            "Checkbutton",
            "Radiobutton",
            "Entry",
            "Spinbox",
        ],
        Widget,
    )
    monkeypatch.setattr(
        gui, "ttk", SimpleNamespace(**widgets, Progressbar=Progressbar, Treeview=Treeview)
    )
    dialogs = Dialogs()
    monkeypatch.setattr(gui, "messagebox", dialogs)
    monkeypatch.setattr(gui, "filedialog", dialogs)
    return dialogs
