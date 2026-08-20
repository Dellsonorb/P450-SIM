"""Dispatch Pilot and M3.1 scenario documents at the shared runtime edge."""

import pathlib

import yaml

from ground_aerial_benchmark.paper_scenarios import (
    canonical_paper_scenario_hash,
    load_paper_matrix,
    load_paper_scenario,
)
from ground_aerial_benchmark.scenarios import (
    ScenarioError,
    canonical_scenario_hash,
    load_benchmark_matrix,
    load_benchmark_scenario,
)


def _document(source):
    if isinstance(source, (str, pathlib.Path)):
        try:
            return yaml.safe_load(pathlib.Path(source).read_text(
                encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ScenarioError("cannot read runtime scenario: {}".format(error))
    return source


def _is_paper_scenario(document):
    return isinstance(document, dict) and "condition" in document


def load_runtime_matrix(source):
    document = _document(source)
    scenarios = document.get("scenarios") if isinstance(document, dict) else None
    if not isinstance(scenarios, list) or not scenarios:
        raise ScenarioError("runtime matrix has no scenarios")
    return (load_paper_matrix(document) if _is_paper_scenario(scenarios[0])
            else load_benchmark_matrix(document))


def load_runtime_scenario(source):
    document = _document(source)
    return (load_paper_scenario(document) if _is_paper_scenario(document)
            else load_benchmark_scenario(document))


def canonical_runtime_scenario_hash(scenario):
    return (canonical_paper_scenario_hash(scenario)
            if hasattr(scenario, "condition") else
            canonical_scenario_hash(scenario))
