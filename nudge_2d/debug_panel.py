"""Tk forms for explicit debug contributions. All behavior lives in the API."""

import json


class ContributionPanel:
    def __init__(self, view, parent):
        self.view, self.sim, self.tk, self.ttk = view, view.sim, view.tk, view.ttk
        self.frame = self.ttk.Frame(parent, padding=6)
        self.ttk.Label(self.frame, text="DEBUG INPUT — separate from Xbox / study conditions", wraplength=350).pack(anchor="w")
        self.reason = self.tk.StringVar(value="operator debug contribution")
        self.ttk.Label(self.frame, text="Update reason").pack(anchor="w")
        self.ttk.Entry(self.frame, textvariable=self.reason, width=38).pack(fill="x")
        self.rectangle = self.tk.StringVar(value="3, 0, 9, 2")
        self.ttk.Label(self.frame, text="Region: xmin, ymin, xmax, ymax (metres)").pack(anchor="w")
        self.ttk.Entry(self.frame, textvariable=self.rectangle).pack(fill="x")
        tabs = self.ttk.Notebook(self.frame)
        tabs.pack(fill="both", expand=True, pady=6)
        environment, planning, motion = [self.ttk.Frame(tabs, padding=6) for _ in range(3)]
        for frame, name in ((environment, "Environmental reports"), (planning, "Preferences"), (motion, "Motion / goal")):
            tabs.add(frame, text=name)
        self.owner = self.tk.StringVar(value="human")
        self.kind = self.tk.StringVar(value="hazard")
        self.field_values = self.tk.StringVar(value='{"risk": 0.8}')
        self.properties = self.tk.StringVar(value="{}")
        self.confidence = self.tk.StringVar(value="0.5")
        self.communicate = self.tk.BooleanVar(value=True)
        self._combo(environment, "Owner", self.owner, ["human", "robot"])
        self._combo(environment, "Report kind", self.kind, ["obstacle", "hazard", "traversability", "uncertainty", "semantic"])
        self._entry(environment, "Environmental fields (JSON)", self.field_values)
        self._entry(environment, "Semantic properties (JSON)", self.properties)
        self._entry(environment, "Confidence in this report [0, 1]", self.confidence)
        self.ttk.Checkbutton(environment, text="Communicate to the other agent", variable=self.communicate).pack(anchor="w")
        self.ttk.Button(environment, text="Add explicit report", command=lambda: self._run(self.annotate)).pack(fill="x")
        self.reports = self.tk.Listbox(environment, height=5, exportselection=False)
        self.reports.pack(fill="both", expand=True, pady=4)
        self.ttk.Button(environment, text="Communicate selected report", command=lambda: self._run(self.share)).pack(fill="x")
        self.ttk.Button(environment, text="Withdraw from selected owner only", command=lambda: self._run(self.withdraw)).pack(fill="x")
        self.owner.trace_add("write", lambda *_: self.refresh_reports())
        self.preference_kind = self.tk.StringVar(value="avoid")
        self.magnitude = self.tk.StringVar(value="5")
        self.duration = self.tk.StringVar(value="10")
        self.preferences = self.tk.StringVar(value="{}")
        self._combo(planning, "Planning region (does not update facts)", self.preference_kind, ["avoid", "prefer", "constraint"])
        self._entry(planning, "Cost density (nonnegative)", self.magnitude)
        self._entry(planning, "Duration seconds (blank = this run)", self.duration)
        self.ttk.Button(planning, text="Apply region preference / constraint", command=lambda: self._run(self.add_preference)).pack(fill="x")
        self.ttk.Button(planning, text="Implicit input: temporary cost only", command=lambda: self._run(self.implicit)).pack(fill="x")
        self._entry(planning, "Human weight overrides (JSON)", self.preferences)
        self.ttk.Button(planning, text="Apply human weights", command=lambda: self._run(
            lambda: self.sim.debug.set_preferences(json.loads(self.preferences.get()), self.reason.get()))).pack(fill="x")
        self.ttk.Button(planning, text="Clear human planning modifications", command=lambda: self._run(
            lambda: self.sim.debug.clear_preferences(self.reason.get()))).pack(fill="x")
        self.ttk.Button(planning, text="Apply scenario debug preset", command=lambda: self._run(self.sim.debug.apply_presets)).pack(fill="x")
        self.motion_v, self.motion_omega = self.tk.StringVar(value="0.2"), self.tk.StringVar(value="0")
        self.motion_duration = self.tk.StringVar(value="0.5")
        self.goal = self.tk.StringVar(value=self.sim.assumed_goal.id)
        self.authority = self.tk.StringVar(value="SHARED")
        self._entry(motion, "Linear velocity (m/s)", self.motion_v)
        self._entry(motion, "Angular velocity (rad/s)", self.motion_omega)
        self._entry(motion, "Motion duration (simulation seconds)", self.motion_duration)
        self.ttk.Button(motion, text="Queue motion (Run / Step to execute)", command=lambda: self._run(lambda:
            self.sim.debug.queue_motion(float(self.motion_v.get()), float(self.motion_omega.get()),
                                        float(self.motion_duration.get()), self.reason.get()))).pack(fill="x")
        self._combo(motion, "Explicit assumed-goal correction", self.goal, [g.id for g in self.sim.candidate_goals])
        self.ttk.Button(motion, text="Change shared assumed goal", command=lambda: self._run(
            lambda: self.sim.debug.change_goal(self.goal.get(), self.reason.get()))).pack(fill="x")
        self._combo(motion, "Authority request (logged only)", self.authority, ["AUTONOMOUS", "SHARED", "HUMAN_DOMINANT"])
        self.ttk.Button(motion, text="Record authority request", command=lambda: self._run(
            lambda: self.sim.debug.request_authority(self.authority.get(), self.reason.get()))).pack(fill="x")
        self.ttk.Label(motion, text="Authority transitions await the existing C++ FSM binding. Safety limits apply to every command.", wraplength=340).pack(anchor="w")
        self.refresh_reports()

    def _entry(self, frame, label, variable):
        self.ttk.Label(frame, text=label, wraplength=340).pack(anchor="w", pady=(5, 0))
        self.ttk.Entry(frame, textvariable=variable).pack(fill="x")

    def _combo(self, frame, label, variable, values):
        self.ttk.Label(frame, text=label, wraplength=340).pack(anchor="w", pady=(5, 0))
        self.ttk.Combobox(frame, textvariable=variable, values=values, state="readonly").pack(fill="x")

    def polygon(self):
        xmin, ymin, xmax, ymax = [float(x.strip()) for x in self.rectangle.get().split(",")]
        if xmin >= xmax or ymin >= ymax:
            raise ValueError("region must have positive width and height")
        return ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax))

    def annotate(self):
        return self.sim.debug.annotate(self.kind.get(), self.polygon(), json.loads(self.field_values.get()),
            json.loads(self.properties.get()), float(self.confidence.get()), self.communicate.get(),
            self.owner.get(), self.reason.get())

    def selected_id(self):
        selection = self.reports.curselection()
        if not selection:
            raise ValueError("select an environmental report first")
        return self._report_ids[selection[0]]

    def share(self):
        self.sim.debug.communicate(self.selected_id(), self.owner.get(), self.reason.get())

    def withdraw(self):
        self.sim.debug.remove_annotation(self.selected_id(), self.owner.get(), self.reason.get())

    def add_preference(self):
        return self.sim.debug.add_preference(self.preference_kind.get(), self.polygon(), float(self.magnitude.get()),
            float(self.duration.get()) if self.duration.get().strip() else None, self.reason.get())

    def implicit(self):
        return self.sim.debug.implicit_correction(self.polygon(), float(self.magnitude.get()),
            float(self.duration.get()) if self.duration.get().strip() else 10, self.reason.get())

    def refresh_reports(self):
        self.reports.delete(0, "end")
        knowledge = self.sim.inspect(self.owner.get())
        self._report_ids = [a.id for a in knowledge.annotations]
        for a in knowledge.annotations:
            self.reports.insert("end", f"{a.id}: {a.kind}, C={a.provenance.confidence}, shared={a.provenance.communicated_to}")

    def _run(self, action):
        from tkinter import messagebox
        try:
            action()
            self.refresh_reports()
            self.view.draw_world()
        except (ValueError, PermissionError) as exc:
            messagebox.showerror("Contribution not applied", str(exc))
