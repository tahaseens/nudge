"""Debug contributions; no Xbox adapter or formal experimental policy."""

from copy import deepcopy
from dataclasses import asdict, replace
import json
from math import isfinite
import re

from nudge_core.contracts import PlanarCommand
from nudge_core.information import EnvironmentalAnnotation, parse_modification, provenance, validate_polygon
from nudge_core.run_logging import route_record


class DebugContributionInterface:
    def __init__(self, simulator):
        self._sim, self._serial = simulator, 0

    def _check(self, reason):
        if self._sim.closed:
            raise ValueError("simulator is closed")
        if self._sim.mode == "trial":
            raise PermissionError("debug contributions are disabled in controlled-trial mode")
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("an update reason is required")

    def _id(self, requested=None):
        self._serial += 1
        value = requested or f"debug-{self._serial}"
        if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", value):
            raise ValueError("contribution ID must use letters, numbers, underscores or hyphens")
        return value

    def _planning_snapshot(self):
        sim = self._sim
        costs = sim.autonomous_objective.path_contributions(sim.current_plan.points)
        return {"route": route_record(sim.current_plan), "autonomous_route": route_record(sim.autonomous_plan),
                "robot_weights": dict(sim.shared_planning.robot_objective_weights),
                "human_weight_overrides": dict(sim.shared_planning.human_weight_overrides),
                "selected_path_robot_cost_contributions": costs,
                "selected_path_effective_cost_contributions": sim.current_plan.cost_contributions,
                "human_induced_cost_difference": sim.current_plan.cost - sum(costs.values()),
                "assumed_goal": sim.assumed_goal.id, "planning_error": sim.planning_error}

    def annotate(self, kind, polygon, values=None, properties=None, confidence=0.5, communicate=True,
                 owner="human", reason="operator environmental report", annotation_id=None):
        self._check(reason)
        if owner not in ("human", "robot") or kind not in ("obstacle", "hazard", "traversability", "uncertainty", "semantic"):
            raise ValueError("annotation requires a known owner and environmental kind")
        sim = self._sim
        knowledge = sim._human_knowledge if owner == "human" else sim.robot_knowledge
        values = {} if values is None else deepcopy(values)
        properties = {} if properties is None else deepcopy(properties)
        if not isinstance(values, dict) or not isinstance(properties, dict):
            raise ValueError("annotation fields and properties must be objects")
        if set(values) - set(knowledge.fields.defaults):
            raise ValueError("annotation must reference existing fields; occupancy uses kind=obstacle")
        if "nudge_cost" in values:
            raise ValueError("corrective costs use planning preferences, not environmental reports")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) or not 0 <= v <= 1 for v in values.values()):
            raise ValueError("annotation field values must be finite numbers in [0, 1]")
        try:
            json.dumps(properties, allow_nan=False)
        except (ValueError, TypeError) as exc:
            raise ValueError("semantic properties must be finite JSON data") from exc
        for key in ("soft_ground", "waterlogged", "heat_source", "active", "electronic"):
            if key in properties and not isinstance(properties[key], bool):
                raise ValueError(f"semantic property '{key}' must be boolean")
        if kind != "obstacle" and not values and not properties:
            raise ValueError("environmental annotation requires fields or semantic properties")
        recipient = sim.robot_knowledge if owner == "human" else sim._human_knowledge
        if communicate and set(values) - set(recipient.fields.defaults):
            raise ValueError("recipient does not support an annotated field")
        annotation = EnvironmentalAnnotation(self._id(annotation_id), kind,
            validate_polygon(polygon, knowledge.geometry.bounds), values, properties,
            provenance({"source": f"debug_{owner}_report", "confidence": confidence,
                        "timestamp_s": sim.time_s, "reason": reason}, owner))
        if communicate and any(r.scope == annotation.id for r in recipient.records):
            raise ValueError("recipient already has a feature scope with this annotation ID")
        before = self._planning_snapshot()
        knowledge.add_annotation(annotation)
        if owner == "robot":
            sim._replan_after_information(reason)
        sim._record_information("KNOWLEDGE_UPDATED", reason, owner=owner, annotation_id=annotation.id,
                                planning_before=before, planning_after=self._planning_snapshot())
        if communicate:
            self.communicate(annotation.id, sender=owner, reason=reason)
        return annotation.id

    def communicate(self, annotation_id, sender="human", reason="explicit environmental information shared"):
        self._check(reason)
        sim = self._sim
        if sender not in ("robot", "human"):
            raise ValueError("sender must be robot or human")
        source, target = ((sim._human_knowledge, sim.robot_knowledge) if sender == "human"
                          else (sim.robot_knowledge, sim._human_knowledge))
        annotation = next((a for a in source.annotations if a.id == annotation_id), None)
        if annotation is None:
            raise ValueError(f"unknown {sender} annotation '{annotation_id}'")
        if target.owner in annotation.provenance.communicated_to:
            raise ValueError("annotation already communicated to this agent")
        if set(annotation.values) - set(target.fields.defaults):
            raise ValueError("recipient does not support an annotated field")
        if any(a.id == annotation_id for a in target.annotations):
            raise ValueError("recipient already has an annotation with this ID")
        before = self._planning_snapshot()
        updated = replace(annotation, provenance=replace(annotation.provenance,
                          communicated_to=annotation.provenance.communicated_to + (target.owner,)))
        target.add_annotation(updated)
        source.annotations = [updated if a.id == annotation_id else a for a in source.annotations]
        source.records = [replace(r, provenance=updated.provenance) if r.scope == annotation_id else r for r in source.records]
        source.revision += 1
        message = {"id": f"communication-{len(sim.shared_planning.communications) + 1}",
                   "sender": sender, "recipient": target.owner, "annotation_id": annotation_id,
                   "timestamp_s": sim.time_s, "reason": reason, "kind": "environmental_report", "payload": asdict(updated)}
        sim.shared_planning.communications.append(message)
        if target.owner == "robot":
            sim._replan_after_information(reason)
        sim._record_information("INFORMATION_COMMUNICATED", reason, communication=message,
                                planning_before=before, planning_after=self._planning_snapshot())

    def remove_annotation(self, annotation_id, owner="human", reason="environmental report withdrawn"):
        self._check(reason)
        if owner not in ("human", "robot"):
            raise ValueError("owner must be robot or human")
        sim = self._sim
        before = self._planning_snapshot()
        knowledge = sim._human_knowledge if owner == "human" else sim.robot_knowledge
        knowledge.remove_annotation(annotation_id)
        if owner == "robot":
            sim._replan_after_information(reason)
        sim._record_information("KNOWLEDGE_UPDATED", reason, owner=owner, retracted_annotation=annotation_id,
                                planning_before=before, planning_after=self._planning_snapshot())

    def _change_planning(self, change, reason, label="PLAN", implicit=False):
        self._check(reason)
        sim, before = self._sim, self._planning_snapshot()
        prior = deepcopy(sim.shared_planning)
        change()
        sim.shared_planning.correction_interpretation = {
            "correction_type": "UNKNOWN" if implicit else label,
            "interpretation_source": "DEBUG_IMPLICIT_UNCLASSIFIED" if implicit else "EXPLICIT",
            "confidence": None, "matched_heuristic_rule_id": 0, "debug_interface": True,
            "timestamp_s": sim.time_s, "reason": reason}
        try:
            sim.replan()
        except ValueError as exc:
            sim.shared_planning = prior
            sim._information.shared = prior
            sim._record_information("DEBUG_CONTRIBUTION_REJECTED", reason, error=str(exc), planning_before=before)
            raise
        sim._record_information("CORRECTION_CLASSIFIED", reason,
            explicit_label=None if implicit else label, inferred_label="UNKNOWN" if implicit else label,
            correction_interpretation=sim.shared_planning.correction_interpretation,
            planning_before=before, planning_after=self._planning_snapshot())

    def set_preferences(self, weights, reason="operator objective preference"):
        if not isinstance(weights, dict):
            raise ValueError("preferences require a feature-to-weight object")
        self._change_planning(lambda: self._sim.shared_planning.human_weight_overrides.update(deepcopy(weights)), reason)

    def add_preference(self, kind, polygon, magnitude=1.0, duration_s=None, reason="operator route preference",
                       modification_id=None, implicit=False):
        self._check(reason)
        sim = self._sim
        modification = parse_modification({"id": self._id(modification_id), "kind": kind, "polygon": polygon,
            "magnitude": magnitude, **({"duration_s": duration_s} if duration_s is not None else {}),
            "provenance": {"source": "debug_implicit_input" if implicit else "debug_operator_preference",
                           "confidence": 0.5, "timestamp_s": sim.time_s, "reason": reason}},
            sim.robot_knowledge.geometry.bounds, sim.time_s)
        if any(m.id == modification.id for m in sim.shared_planning.modifications):
            raise ValueError("duplicate planning modification ID")
        self._change_planning(lambda: sim.shared_planning.modifications.append(modification), reason, implicit=implicit)
        return modification.id

    def implicit_correction(self, polygon, magnitude=5.0, duration_s=10.0, reason="implicit debug intervention"):
        return self.add_preference("avoid", polygon, magnitude, duration_s, reason, implicit=True)

    def clear_preferences(self, reason="operator cleared planning modifications"):
        def clear():
            self._sim.shared_planning.human_weight_overrides.clear()
            self._sim.shared_planning.modifications.clear()
        self._change_planning(clear, reason)

    def change_goal(self, goal_id, reason="explicit operator goal correction"):
        self._check(reason)
        if goal_id not in {g.id for g in self._sim.candidate_goals}:
            raise ValueError("goal must reference a candidate goal")
        self._change_planning(lambda: setattr(self._sim.shared_planning, "assumed_goal_id", goal_id), reason, label="GOAL")
        self._sim._record_information("GOAL_ASSUMPTION_CHANGED", reason)

    def queue_motion(self, v, omega, duration_s=0.5, reason="debug physical motion correction"):
        self._check(reason)
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) for x in (v, omega, duration_s)) or duration_s <= 0:
            raise ValueError("motion and duration must be finite, with positive duration")
        sim = self._sim
        sim._motion_before = self._planning_snapshot()
        sim._queued_motion, sim._motion_until = PlanarCommand(v, omega), sim.time_s + duration_s
        sim._motion_replan_pending = True
        sim.complete = False
        sim.shared_planning.correction_interpretation = {"correction_type": "MOTION", "interpretation_source": "EXPLICIT",
                                                        "debug_interface": True, "reason": reason}
        sim._record_information("CORRECTION_CLASSIFIED", reason, explicit_label="MOTION", inferred_label="MOTION",
                                requested_command={"v": v, "omega": omega}, duration_s=duration_s,
                                planning_before=sim._motion_before)

    def request_authority(self, authority, reason="debug authority request"):
        self._check(reason)
        if authority not in ("AUTONOMOUS", "SHARED", "HUMAN_DOMINANT"):
            raise ValueError("unknown authority state")
        self._sim.shared_planning.requested_authority = authority
        self._sim.shared_planning.correction_interpretation = {"correction_type": "AUTHORITY", "interpretation_source": "EXPLICIT",
                                                             "debug_interface": True, "reason": reason}
        self._sim._record_information("DEBUG_AUTHORITY_REQUESTED", reason, requested_authority=authority,
                                     applied=False, limitation="Existing C++ FSM is not bound to the 2D adapter")

    def apply_presets(self):
        self._check("scenario-defined debug preset")
        return [self.add_preference(p["kind"], p["polygon"], p.get("magnitude", 1), p.get("duration_s"),
                                   reason=p.get("provenance", {}).get("reason", "scenario-defined debug preset"),
                                   modification_id=p["id"]) for p in self._sim._information.debug_presets]
