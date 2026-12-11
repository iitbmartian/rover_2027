import tkinter as tk

LEGEND = (
    "W/S forward-reverse    A/D left-right (mode-dependent)\n"
    "C sweep to straight (explicit)    Space stop    Shift boost\n"
    "1 to 4 pick a steering mode    M drive or arm\n"
    "X brake / release    +/- speed    Q / Esc quit"
)


class WindowView:
    """The widgets of the teleop window. Holds no driving state.

    Example:
        view = WindowView(tk.Tk(), on_brake=node.toggle_brake, arm_legend="shoulder R/F")
    """

    def __init__(self, root, on_brake, arm_legend):
        pad = {"padx": 12, "pady": 4}

        # takefocus=0 and no focus on click, so the drive keys keep working
        self.brake_button = tk.Button(
            root,
            command=on_brake,
            takefocus=0,
            font=("TkDefaultFont", 14, "bold"),
            fg="white",
            activeforeground="white",
        )
        self.brake_button.pack(fill="x", padx=12, pady=(10, 2))
        self.mode_var = tk.StringVar()
        tk.Label(root, textvariable=self.mode_var, font=("TkDefaultFont", 16, "bold")).pack(
            anchor="w", **pad
        )

        keys_frame = tk.Frame(root)
        keys_frame.pack(anchor="w", padx=12, pady=6)
        self.key_labels = {}
        for k in ("w", "a", "s", "d", "shift"):
            text = "SHIFT" if k == "shift" else k.upper()
            lbl = tk.Label(
                keys_frame,
                text=text,
                font=("TkFixedFont", 12, "bold"),
                width=6 if k != "shift" else 7,
                relief="groove",
                fg="#aaaaaa",
            )
            lbl.pack(side="left", padx=3)
            self.key_labels[k] = lbl

        self.aim_var = tk.StringVar(value="")
        tk.Label(root, textvariable=self.aim_var, font=("TkFixedFont", 12)).pack(anchor="w", **pad)

        text = f"{LEGEND}\nArm keys: {arm_legend}"
        tk.Label(
            root, text=text, justify="left", wraplength=390, font=("TkDefaultFont", 9), fg="#555555"
        ).pack(anchor="w", **pad)

        self.focus_var = tk.StringVar(value="click here, then drive with the keyboard")
        self.focus_label = tk.Label(
            root,
            textvariable=self.focus_var,
            font=("TkDefaultFont", 9, "italic"),
            fg="#888888",
        )
        self.focus_label.pack(anchor="w", side="bottom", padx=12, pady=8)

    @staticmethod
    def brake_label(engaged, unsent=False):
        """(text, colour) of the button: BRAKE while driving is allowed, RELEASE while the brake is
        on, STOP NOT SENT while a request waits."""
        if unsent:
            return "STOP NOT SENT", "#e65100"
        return ("RELEASE", "#2e7d32") if engaged else ("BRAKE", "#c62828")

    def show_brake(self, engaged, unsent=False):
        """The button for this brake state, as brake_label gives it."""
        text, colour = self.brake_label(engaged, unsent)
        self.brake_button.configure(text=text, bg=colour, activebackground=colour)

    def show(self, status, down, aim):
        """The mode line, the held keys and a detail line (the aim, or the arm axes moving)."""
        self.mode_var.set(status)
        for key, label in self.key_labels.items():
            label.configure(fg="#000000" if down[key] else "#aaaaaa")
        self.aim_var.set(aim)

    def show_focus(self, focused):
        """Whether the keyboard reaches the window."""
        if focused:
            self.focus_var.set("click here, then drive with the keyboard")
        else:
            self.focus_var.set("NOT FOCUSED, click here to drive")
        self.focus_label.configure(fg="#888888" if focused else "#cc4444")
