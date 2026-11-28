"""Tk debug view. All state, planning, costs, and stepping stay in the library."""

from math import ceil, cos, sin


def layer_color(value, name):
    if name == "environmental_confidence":
        # Orange unknown -> pale green known.
        return f"#{int(245 - 60 * value):02x}{int(155 + 75 * value):02x}{int(95 + 105 * value):02x}"
    return f"#ff{int(250 - 160 * value):02x}{int(250 - 160 * value):02x}"


class DebugView:
    def __init__(self, simulator):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk, self.sim = tk, ttk, simulator
        self.root = tk.Tk()
        self.root.title(f"Nudge 2D — {simulator.scenario_id} [{simulator.mode}]")
        self.root.geometry(f"{min(1500, self.root.winfo_screenwidth() - 80)}x{min(1000, self.root.winfo_screenheight() - 100)}")
        self.running = False
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        toolbar = ttk.Frame(self.root, padding=6)
        toolbar.pack(fill="x")
        ttk.Button(toolbar, text="Run / pause", command=self.toggle).pack(side="left")
        ttk.Button(toolbar, text="Step", command=self.step).pack(side="left")
        ttk.Button(toolbar, text="Apply robot weights / replan", command=self.replan,
                   state="disabled" if simulator.mode == "trial" else "normal").pack(side="left")
        ttk.Label(toolbar, text=f"Mode: {simulator.mode} — debug contributions are not Xbox / formal conditions").pack(side="left", padx=10)
        self.status = tk.StringVar()
        ttk.Label(self.root, textvariable=self.status, padding=6, wraplength=1300).pack(fill="x")
        weights = ttk.Frame(self.root, padding=6)
        weights.pack(fill="x")
        self.weights = {}
        for name, value in simulator.shared_planning.robot_objective_weights.items():
            ttk.Label(weights, text=name).pack(side="left")
            variable = tk.StringVar(value=str(value))
            self.weights[name] = variable
            ttk.Entry(weights, textvariable=variable, width=6,
                      state="disabled" if simulator.mode == "trial" else "normal").pack(side="left", padx=4)
        layers = ttk.Frame(self.root, padding=6)
        layers.pack(fill="x")
        self.view_source = tk.StringVar(value="robot")
        source_values = ["robot", "human", "shared"] + ([] if simulator.mode == "trial" else ["ground_truth", "difference"])
        ttk.Label(layers, text="Information source:").pack(side="left")
        source = ttk.Combobox(layers, textvariable=self.view_source, state="readonly", values=source_values, width=14)
        source.pack(side="left", padx=4)
        source.bind("<<ComboboxSelected>>", lambda _: self.draw_world())
        ttk.Label(layers, text="Scalar layer:").pack(side="left")
        self.layer = tk.StringVar(value="environmental_confidence")
        chooser = ttk.Combobox(layers, textvariable=self.layer, state="readonly", width=26,
                               values=["none", *simulator.robot_knowledge.fields.defaults, "corrective_cost"])
        chooser.pack(side="left")
        chooser.bind("<<ComboboxSelected>>", lambda _: self.draw_world())
        ttk.Button(layers, text="Feature provenance", command=self.show_provenance).pack(side="left", padx=4)
        self.occupancy = tk.BooleanVar(value=True)
        ttk.Checkbutton(layers, text="occupancy", variable=self.occupancy, command=self.draw_world).pack(side="left")
        ttk.Label(layers, text="confidence: orange=unknown, green=known; other fields: red=high").pack(side="left", padx=6)
        toggles = ttk.Frame(self.root, padding=6)
        toggles.pack(fill="x")
        self.layer_toggles = {}
        for index, name in enumerate(simulator.robot_knowledge.fields.defaults):
            value = tk.BooleanVar(value=False)
            self.layer_toggles[name] = value
            ttk.Checkbutton(toggles, text=name, variable=value, command=self.draw_world).grid(row=index // 4, column=index % 4, sticky="w")
        paths = ttk.Frame(self.root, padding=6)
        paths.pack(fill="x")
        self.path_toggles = {}
        for index, (name, text, default) in enumerate([("robot", "Robot autonomous path (blue dashed)", True),
                                    ("final", "Final selected path (blue solid)", True),
                                    ("human", "Communicated human preferences (purple)", True),
                                    ("corrective", "Corrective cost overlay (not an environmental fact)", False)]):
            value = tk.BooleanVar(value=default)
            self.path_toggles[name] = value
            ttk.Checkbutton(paths, text=text, variable=value, command=self.draw_world).grid(row=index // 2, column=index % 2, sticky="w")
        self.source_status = tk.StringVar()
        ttk.Label(self.root, textvariable=self.source_status, padding=4, wraplength=1300).pack(fill="x")
        body = ttk.Panedwindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True)
        drawing = ttk.Frame(body)
        body.add(drawing, weight=3)
        self.canvas = tk.Canvas(drawing, width=860, height=580, background="white")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _: self.draw_world())
        self.detail = tk.StringVar()
        ttk.Label(self.root, textvariable=self.detail, padding=6, justify="left", wraplength=1300).pack(fill="x")
        self.panel = None
        if simulator.mode != "trial":
            from .debug_panel import ContributionPanel
            self.panel = ContributionPanel(self, body)
            body.add(self.panel.frame, weight=1)
        self.draw_world()
        self.root.after(30, self.tick)

    def xy(self, x, y):
        xmin, ymin, xmax, ymax = self.sim.robot_knowledge.geometry.bounds
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if width < 10:
            width, height = 960, 640
        scale = min((width - 40) / (xmax - xmin), (height - 40) / (ymax - ymin))
        return 20 + (x - xmin) * scale, height - 20 - (y - ymin) * scale

    def draw_world(self):
        c = self.canvas
        c.delete("all")
        source = self.view_source.get()
        selected = self.sim.inspect(source if source != "shared" else "robot")
        comparison = None
        if source == "difference":
            selected, comparison = selected
        if source == "ground_truth":
            geometry, fields = selected.geometry, selected.fields
        else:
            view = selected.planning_view()
            geometry, fields = view.geometry, view.fields
        xmin, ymin, xmax, ymax = geometry.bounds
        resolution = self.sim.config["grid_resolution"]
        names = [name for name, value in self.layer_toggles.items() if value.get()]
        if self.layer.get() != "none" and self.layer.get() not in names:
            names.append(self.layer.get())
        if self.path_toggles["corrective"].get() and "corrective_cost" not in names:
            names.append("corrective_cost")
        if names:
            for ix in range(ceil((xmax - xmin) / resolution)):
                for iy in range(ceil((ymax - ymin) / resolution)):
                    x, y = xmin + ix * resolution, ymin + iy * resolution
                    colors = []
                    for name in names:
                        px, py = x + resolution / 2, y + resolution / 2
                        if name == "corrective_cost":
                            value = sum(m.density(px, py) for m in self.sim.shared_planning.modifications if m.kind != "constraint")
                            value = value / (1 + value)
                        else:
                            value = selected.at(name, px, py) if name in fields.defaults else 0.0
                            if comparison is not None:
                                other = comparison.at(name, px, py) if name in comparison.fields.defaults else 0.0
                                value = abs(value - other)
                        color = layer_color(value, "difference" if comparison is not None else name)
                        colors.append(tuple(int(color[i:i+2], 16) for i in (1, 3, 5)))
                    fill = "#" + "".join(f"{int(sum(c[i] for c in colors) / len(colors)):02x}" for i in range(3))
                    c.create_rectangle(*self.xy(x, y), *self.xy(min(x + resolution, xmax), min(y + resolution, ymax)),
                                       fill=fill, outline="")
        c.create_rectangle(*self.xy(xmin, ymin), *self.xy(xmax, ymax), outline="#45515e", width=2)
        if self.occupancy.get():
            for polygon in geometry.obstacles:
                c.create_polygon(*(v for p in polygon for v in self.xy(*p)), fill="#344150", outline="#18212b")
            if comparison is not None:
                for polygon in comparison.planning_view().geometry.obstacles:
                    c.create_polygon(*(v for p in polygon for v in self.xy(*p)), fill="", outline="#b44b9a", width=3)
        for region in fields.regions:
            x, y = region.polygon[0]
            c.create_text(*self.xy(x + 0.2, y + 0.25), text=region.id, anchor="sw", fill="#544131")
        for obj in fields.objects:
            x, y = self.xy(*obj.position)
            c.create_oval(x - 4, y - 4, x + 4, y + 4, fill="#8950a0")
            c.create_text(x + 8, y, text=obj.id, anchor="w", fill="#603878")
        for goal in self.sim.candidate_goals:
            x, y = self.xy(*goal.pose[:2])
            active = goal.id == self.sim.assumed_goal.id
            c.create_oval(x - 9, y - 9, x + 9, y + 9, outline="#126333" if active else "#666", width=3)
            c.create_text(x, y - 20, text=goal.id + (" (assumed)" if active else ""))
        if self.path_toggles["robot"].get() and len(self.sim.autonomous_plan.points) > 1:
            c.create_line(*(v for p in self.sim.autonomous_plan.points for v in self.xy(*p)), fill="#78a3e0", width=3, dash=(6, 4))
        if self.path_toggles["final"].get() and len(self.sim.current_plan.points) > 1:
            c.create_line(*(v for p in self.sim.current_plan.points for v in self.xy(*p)), fill="#2461c4", width=3)
        if self.path_toggles["human"].get():
            for modification in self.sim.shared_planning.modifications:
                c.create_polygon(*(v for p in modification.polygon for v in self.xy(*p)), fill="", outline="#9b37a5", width=3, dash=(4, 3))
                px, py = modification.polygon[0]
                c.create_text(*self.xy(px, py), text=f"human {modification.kind}: {modification.id}", anchor="sw", fill="#84278c")
                if modification.kind == "prefer":
                    center = tuple(sum(p[i] for p in modification.polygon) / len(modification.polygon) for i in (0, 1))
                    c.create_line(*self.xy(self.sim.state.x, self.sim.state.y), *self.xy(*center), fill="#9b37a5", dash=(4, 3), arrow="last")
        records = selected.records
        sources = sorted({r.provenance.source for r in records})
        if comparison is not None:
            sources = sorted(set(sources) | {r.provenance.source for r in comparison.records})
        self.source_status.set(f"Layer owner: {source} | sources: {', '.join(sources)} | layers: {', '.join(names) or 'none'}"
                               + (" | absolute robot-human difference" if comparison is not None else "")
                               + (" | multiple scalar layers blended" if len(names) > 1 else ""))
        self.draw_robot()

    def show_provenance(self):
        source = self.view_source.get()
        selected = self.sim.inspect("robot" if source == "shared" else source)
        snapshots = selected if source == "difference" else (selected,)
        window = self.tk.Toplevel(self.root)
        window.title(f"Feature provenance — {source}")
        text = self.tk.Text(window, width=110, height=28, wrap="word")
        text.pack(fill="both", expand=True)
        for snapshot in snapshots:
            text.insert("end", f"OWNER: {getattr(snapshot, 'owner', 'simulator')}\n")
            for record in snapshot.records:
                p = record.provenance
                text.insert("end", f"{record.scope} / {record.feature}: {record.value}\n"
                            f"  source={p.source} confidence={p.confidence} timestamp_s={p.timestamp_s} "
                            f"communicated_to={p.communicated_to} reason={p.reason}\n")
        if source == "shared":
            shared = self.sim.shared_planning
            text.insert("end", f"\nSHARED PLANNING\nRobot weights: {shared.robot_objective_weights}\n"
                        f"Human weight overrides: {shared.human_weight_overrides}\n")
            for modification in shared.modifications:
                text.insert("end", f"{modification.id}: {modification.kind} {modification.provenance}\n")
        text.configure(state="disabled")

    def draw_robot(self):
        c, s = self.canvas, self.sim.state
        c.delete("robot")
        x, y = self.xy(s.x, s.y)
        c.create_oval(x - 10, y - 10, x + 10, y + 10, fill="#182b45", tags="robot")
        c.create_line(x, y, *self.xy(s.x + 0.5 * cos(s.heading), s.y + 0.5 * sin(s.heading)),
                      fill="#182b45", width=3, arrow="last", tags="robot")
        for command, color, offset in ((self.sim.autonomous_command, "#ef7d11", 0),
                                       (self.sim.executed_command, "#20a8aa", 3)):
            c.create_line(x + offset, y + offset, *self.xy(s.x + command.v * cos(s.heading), s.y + command.v * sin(s.heading)),
                          fill=color, width=2, arrow="last", tags="robot")
        self.status.set(f"t={self.sim.time_s:.1f}s   pose=({s.x:.2f}, {s.y:.2f}, {s.heading:.2f})   "
                        f"C_E={self.sim.environmental_confidence:.2f}   authority=AUTONOMOUS   "
                        f"{'COMPLETE' if self.sim.complete else 'RUNNING' if self.running else 'PAUSED'}")
        interpretation = self.sim.shared_planning.correction_interpretation
        interpretation_label = (f"{interpretation['correction_type']} ({interpretation.get('interpretation_source', 'debug')})"
                                if interpretation else "none")
        self.detail.set(f"plan={self.sim.current_plan.id} cost={self.sim.current_plan.cost:.2f} regions={', '.join(self.sim.current_plan.region_ids)}\n"
                        f"Robot weights: {self.sim.shared_planning.robot_objective_weights} | Human overrides: {self.sim.shared_planning.human_weight_overrides}\n"
                        f"Robot goal: {self.sim.shared_planning.robot_assumed_goal_id} | Shared assumed goal: {self.sim.assumed_goal.id} | "
                        f"Correction: {interpretation_label} | Safety override: {self.sim.safety_override_active} | "
                        f"C_A / C_C and heuristic classification: unimplemented. {self.sim.planning_error or ''}")

    def replan(self):
        from tkinter import messagebox
        try:
            if self.sim.mode == "trial":
                raise PermissionError("robot weight editing is disabled in trial mode")
            self.sim.replan({name: float(v.get()) for name, v in self.weights.items()})
            self.draw_world()
        except (ValueError, PermissionError) as exc:
            messagebox.showerror("Cannot replan", str(exc))

    def toggle(self):
        self.running = not self.running
        self.draw_robot()

    def step(self):
        old_plan = self.sim.current_plan.id
        self.sim.step()
        if old_plan != self.sim.current_plan.id:
            self.draw_world()
        else:
            self.draw_robot()

    def tick(self):
        if self.running and not self.sim.complete:
            self.step()
        self.root.after(30, self.tick)

    def close(self):
        self.running = False
        self.sim.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()
