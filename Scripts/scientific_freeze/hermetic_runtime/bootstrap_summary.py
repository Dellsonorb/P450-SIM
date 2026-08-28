"""Adapt nested bootstrap evidence to the unchanged readiness schema."""

from __future__ import annotations

from collections.abc import Mapping

from .bootstrap import REQUIRED_SENSOR_TOPICS


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _list(value):
    return value if isinstance(value, list) else []


def _nonnegative_int(value, *, invalid=1):
    return value if isinstance(value, int) and value >= 0 else invalid


def _identity(record):
    source = _mapping(record)
    identity = (source.get("pid"), source.get("start_time_ticks"))
    return identity if all(isinstance(item, int) for item in identity) else None


def summarize_bootstrap_audit(report):
    """Return the exact bootstrap section consumed by ``readiness.py``.

    Every readiness field is derived from leaf evidence. A nested report's
    top-level ``complete`` value is necessary, but never sufficient.
    """
    source = _mapping(report)
    observation = _mapping(source.get("observation"))
    evaluation = _mapping(source.get("evaluation"))
    process = _mapping(observation.get("process_audit"))
    stability = _mapping(observation.get("post_sample_process_stability"))
    gate = _mapping(observation.get("gate"))
    interlock = _mapping(source.get("interlock_final"))
    reasons = []

    if source.get("schema_version") != 1 or source.get("kind") != (
            "GATE_HELD_INFRASTRUCTURE_BOOTSTRAP"):
        reasons.append("SOURCE_SCHEMA_INVALID")
    if source.get("complete") is not True or _list(
            source.get("failure_reasons")):
        reasons.append("SOURCE_REPORT_NOT_COMPLETE")
    if source.get("status") != "PASS":
        reasons.append("SOURCE_STATUS_NOT_PASS")
    if (evaluation.get("complete") is not True or
            _list(evaluation.get("failure_reasons"))):
        reasons.append("SOURCE_EVALUATION_INCOMPLETE")
    if _list(source.get("errors")):
        reasons.append("SOURCE_RUNTIME_ERRORS_PRESENT")

    if (process.get("complete") is not True or
            _list(process.get("failure_reasons")) or
            _list(process.get("missing_roles")) or
            _list(process.get("duplicate_roles"))):
        reasons.append("POST_SAMPLE_PROCESS_INCOMPLETE")
    required_roles = (
        "roscore_master", "gzserver", "px4", "mavros",
        "orchestrator", "preflight_gate")
    roles = _mapping(process.get("roles"))
    if any(not isinstance(roles.get(role), Mapping) for role in required_roles):
        reasons.append("POST_SAMPLE_PROCESS_INCOMPLETE")

    identity_checks = _mapping(stability.get("identity_checks"))
    gate_chain = _mapping(stability.get("gate_identity"))
    if (stability.get("complete") is not True or
            _list(stability.get("failure_reasons")) or
            identity_checks.get("gzserver_wrapper") is not True or
            identity_checks.get("gzserver_payload") is not True or
            gate_chain.get("initial") != gate_chain.get("final") or
            len(_list(gate_chain.get("initial"))) != 2 or
            any(not isinstance(item, int)
                for item in _list(gate_chain.get("initial")))):
        reasons.append("POST_SAMPLE_IDENTITY_STABILITY_INCOMPLETE")

    gate_role = _mapping(roles.get("preflight_gate"))
    post_sample_gate_held = (
        gate_role.get("state") in ("T", "t") and
        gate.get("sentinel_complete") is True and
        gate.get("state") in ("T", "t") and
        _identity(gate_role) is not None and
        _list(gate_chain.get("final")) == list(_identity(gate_role) or ()))
    if not post_sample_gate_held:
        reasons.append("POST_SAMPLE_GATE_NOT_HELD")

    gazebo = _mapping(process.get("gzserver_contract"))
    wrappers = _list(gazebo.get("wrapper_candidates"))
    payloads = _list(gazebo.get("payload_candidates"))
    foreign_payloads = _list(gazebo.get("foreign_payloads"))
    wrapper_identity = _identity(gazebo.get("accepted_wrapper"))
    payload_identity = _identity(gazebo.get("accepted_payload"))
    logical_gzserver_count = int(
        gazebo.get("complete") is True and
        not _list(gazebo.get("failure_reasons")) and
        len(wrappers) == 1 and len(payloads) == 1 and
        wrapper_identity is not None and payload_identity is not None and
        not foreign_payloads)
    logical_duplicate_count = (
        max(0, len(wrappers) - 1) + max(0, len(payloads) - 1) +
        len(foreign_payloads))
    if logical_gzserver_count != 1 or logical_duplicate_count != 0:
        reasons.append("LOGICAL_GZSERVER_CONTRACT_INVALID")

    environment_audits = _mapping(process.get("environment_audits"))
    path_violations = []
    incomplete_path_audits = 0
    environment_forbidden_hits = []
    missing_path_audits = sorted(
        role for role in required_roles
        if not isinstance(environment_audits.get(role), Mapping))
    incomplete_path_audits += len(missing_path_audits)
    for role, raw_audit in environment_audits.items():
        audit = _mapping(raw_audit)
        violations = _list(audit.get("violations"))
        path_violations.extend({"role": role, "violation": item}
                               for item in violations)
        environment_forbidden_hits.extend(
            {"role": role, "hit": item}
            for item in _list(audit.get("forbidden_hits")))
        if audit.get("complete") is not True:
            incomplete_path_audits += 1
    path_violation_count = len(path_violations) + incomplete_path_audits
    if path_violation_count:
        reasons.append("RUNTIME_PATH_VIOLATION")

    plugin = _mapping(observation.get("plugin_loading"))
    plugin_records = _list(plugin.get("records"))
    plugin_names = [
        _mapping(item).get("library") for item in plugin_records]
    plugin_record_invalid = any(
        not isinstance(item, Mapping) or
        not isinstance(item.get("library"), str) or
        not item.get("library") or item.get("loaded") is not True or
        not _list(item.get("allowed_mapped_paths"))
        for item in plugin_records)
    required_plugins_loaded = (
        plugin.get("required_count") == 22 and
        plugin.get("loaded_count") == 22 and
        len(plugin_records) == 22 and len(set(plugin_names)) == 22 and
        not _list(plugin.get("missing_required")) and
        not plugin_record_invalid)
    if (plugin.get("required_count") != 22 or
            plugin.get("loaded_count") != 22 or
            len(plugin_records) != 22 or
            _list(plugin.get("missing_required"))):
        reasons.append("REQUIRED_PLUGIN_MAPPING_INCOMPLETE")
    if plugin_record_invalid or len(set(plugin_names)) != 22:
        reasons.append("REQUIRED_PLUGIN_RECORD_INVALID")

    configured_topics = _list(
        _mapping(source.get("configuration")).get(
            "required_sensor_topics"))
    topic_contract_ok = (
        len(configured_topics) == len(REQUIRED_SENSOR_TOPICS) and
        set(configured_topics) == set(REQUIRED_SENSOR_TOPICS))
    if not topic_contract_ok:
        reasons.append("REQUIRED_TOPIC_CONTRACT_MISMATCH")
    topics = _mapping(observation.get("topics"))
    missing_topics = []
    for topic in REQUIRED_SENSOR_TOPICS:
        item = _mapping(topics.get(topic))
        if not (item.get("present") is True and
                item.get("message_received") is True and
                item.get("returncode") == 0):
            missing_topics.append(topic)
    if missing_topics:
        reasons.append("REQUIRED_TOPIC_EVIDENCE_INCOMPLETE")

    history = _mapping(observation.get("historical_path_audit"))
    history_hits = _list(history.get("hits"))
    process_history_hits = _list(process.get("forbidden_hits"))
    historical_path_hit_count = (
        _nonnegative_int(history.get("hit_count")) +
        len(process_history_hits) + len(environment_forbidden_hits))
    if (history.get("hit_count") != 0 or history_hits or
            process_history_hits or environment_forbidden_hits):
        reasons.append("HISTORICAL_PATH_HIT")

    loader = _mapping(observation.get("loader_log_audit"))
    loader_errors = list(_list(loader.get("errors")))
    if loader.get("error_count") != len(loader_errors):
        loader_errors.append({
            "reason": "LOADER_ERROR_COUNT_MISMATCH",
            "declared_error_count": loader.get("error_count"),
        })
    if (loader.get("scanned_file_count", 0) <= 0 or
            loader.get("error_count") != 0 or loader_errors):
        reasons.append("SHARED_LIBRARY_LOADER_ERROR")

    mission = _mapping(observation.get("mission_boundary"))
    mavros = _mapping(observation.get("mavros_state"))
    viewpoint = _mapping(observation.get("viewpoint_state"))
    negative_boolean_contract = (
        (gate, ("release_token_present", "resume_ack_present")),
        (mission, (
            "release_token_present", "resume_ack_present",
            "result_present", "acceptance_present", "t0_latched")),
        (interlock, ("release_token_present", "resume_ack_present")),
    )
    mission_boundary_evidence_complete = all(
        record.get(key) is False
        for record, keys in negative_boolean_contract for key in keys)
    mission_boundary_evidence_complete = (
        mission_boundary_evidence_complete and
        interlock.get("sentinel_present") is True and
        isinstance(mission.get("dangerous_states"), list) and
        isinstance(mission.get("ground_activity_states"), list) and
        mavros.get("message_received") is True and
        mavros.get("connected") is True and
        mavros.get("armed") is False and
        viewpoint.get("message_received") is True and
        viewpoint.get("state") == "IDLE" and
        viewpoint.get("generation") == 0)
    if not mission_boundary_evidence_complete:
        reasons.append("MISSION_BOUNDARY_EVIDENCE_INCOMPLETE")
    release_token_present = any(value is True for value in (
        gate.get("release_token_present"),
        mission.get("release_token_present"),
        interlock.get("release_token_present")))
    resume_ack_present = any(value is True for value in (
        gate.get("resume_ack_present"),
        mission.get("resume_ack_present"),
        interlock.get("resume_ack_present")))
    mission_activity = []
    for name in ("result_present", "acceptance_present", "t0_latched"):
        if mission.get(name) is True:
            mission_activity.append(name)
    mission_activity.extend(
        f"dangerous:{item}" for item in
        _list(mission.get("dangerous_states")))
    mission_activity.extend(
        f"ground:{item}" for item in
        _list(mission.get("ground_activity_states")))
    if mavros.get("armed") is True:
        mission_activity.append("p450_armed")
    if (mavros.get("message_received") is not True or
            mavros.get("connected") is not True):
        mission_activity.append("mavros_state_invalid")
    if (viewpoint.get("message_received") is not True or
            viewpoint.get("state") != "IDLE" or
            viewpoint.get("generation") != 0):
        mission_activity.append("viewpoint_mission_not_idle")
    mission_activity_count = len(mission_activity)
    mission_gate_held = (
        _mapping(source.get("configuration")).get(
            "mission_gate_policy") == "NEVER_RELEASE" and
        post_sample_gate_held and
        stability.get("complete") is True and
        mission_boundary_evidence_complete and
        not release_token_present and not resume_ack_present and
        mission_activity_count == 0)
    if not mission_gate_held or release_token_present or resume_ack_present:
        reasons.append("MISSION_BOUNDARY_VIOLATION")
    if mission_activity_count:
        reasons.append("MISSION_ACTIVITY_OBSERVED")

    raw_teardown = _mapping(source.get("teardown"))
    owned_after = _nonnegative_int(
        raw_teardown.get("owned_process_count_after"))
    occupied_port_count = 0
    if raw_teardown.get("owned_ports_clear") is not True:
        occupied_port_count += 1
    fixed_ports = _list(raw_teardown.get("fixed_network_ports"))
    occupied_fixed = sum(
        1 for item in fixed_ports
        if not isinstance(item, Mapping) or item.get("available") is not True)
    occupied_port_count += occupied_fixed
    if (raw_teardown.get("fixed_network_ports_clear") is not True and
            occupied_fixed == 0):
        occupied_port_count += 1
    teardown_complete = (
        raw_teardown.get("complete") is True and owned_after == 0 and
        not _list(raw_teardown.get("owned_processes_after")) and
        occupied_port_count == 0 and
        raw_teardown.get("owned_ports_clear") is True and
        raw_teardown.get("fixed_network_ports_clear") is True)
    if not teardown_complete:
        reasons.append("BOOTSTRAP_TEARDOWN_INCOMPLETE")

    reasons = sorted(set(reasons))
    return {
        "schema_version": 1,
        "complete": not reasons,
        "mission_gate_held": mission_gate_held,
        "release_token_present": release_token_present,
        "mission_activity_count": mission_activity_count,
        "logical_gzserver_count": logical_gzserver_count,
        "logical_gzserver_duplicate_count": logical_duplicate_count,
        "required_plugins_loaded": required_plugins_loaded,
        "required_topic_count": len(REQUIRED_SENSOR_TOPICS),
        "missing_required_topics": missing_topics,
        "shared_library_loader_errors": loader_errors,
        "historical_path_hit_count": historical_path_hit_count,
        "path_violation_count": path_violation_count,
        "teardown": {
            "complete": teardown_complete,
            "owned_process_count_after": owned_after,
            "occupied_port_count_after": occupied_port_count,
        },
        "failure_reasons": reasons,
        "validation": {
            "source_status": source.get("status"),
            "source_evaluation_complete": evaluation.get("complete"),
            "post_sample_process_complete": process.get("complete"),
            "post_sample_stability_complete": stability.get("complete"),
            "required_plugin_count": plugin.get("required_count"),
            "loaded_plugin_count": plugin.get("loaded_count"),
            "configured_required_topics": configured_topics,
            "post_sample_gate_state": gate.get("state"),
            "resume_ack_present": resume_ack_present,
            "mission_activity": mission_activity,
            "path_violations": path_violations,
            "missing_path_audits": missing_path_audits,
            "mission_boundary_evidence_complete": (
                mission_boundary_evidence_complete),
        },
    }
