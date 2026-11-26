"""Case model, strict JSON and input validation (no opensim)."""
import copy
import json
import math
from pathlib import Path

import pytest

from griplab.core.case import Case, Tolerances, load_case, parse_case, strict_json_loads
from griplab.core.states import GripLabError, Reason, Source

ROOT = Path(__file__).resolve().parents[2]
FIRST = ROOT / "cases" / "first_case_load_only.json"
ANALYTIC = ROOT / "tests" / "fixtures" / "analytic_case.json"


def first() -> dict:
    return json.loads(FIRST.read_text(encoding="utf-8"))


def analytic() -> dict:
    return json.loads(ANALYTIC.read_text(encoding="utf-8"))


def edited(base, fn):
    d = copy.deepcopy(base)
    fn(d)
    return d


def expect(data, reason, field):
    with pytest.raises(GripLabError) as ei:
        parse_case(data)
    assert ei.value.reason == reason, (ei.value.reason, ei.value.message)
    assert ei.value.field == field, (ei.value.field, ei.value.message)


# ---------------------------------------------------------------- happy paths


def test_first_case_parses_with_exact_values():
    case = load_case(FIRST)
    assert isinstance(case, Case)
    pose = case.poses[0]
    assert pose.id == "ref"
    assert pose.values_rad["PIP_flex"] == math.radians(45)
    assert pose.source_values["PIP_flex"] == 45
    assert pose.source_unit == "deg"
    assert pose.time_s is None
    assert case.load.force_N == (0.0, -1.0, 0.0)
    assert case.load.point_local_m == (0.001614, -0.023009, 0.004969)
    assert case.load.force_frame == "ground"
    assert case.scope.human_contribution_Nm["PIP_flex"] == 0.0
    assert case.scope.solver == "single"
    assert case.scope.target_coordinates == ("PIP_flex",)
    assert case.candidates == ()
    assert case.hardware is None
    assert case.pose_range is None
    assert case.tolerances == Tolerances()
    assert case.schema == "griplab-case/0.1"
    assert case.model.sha256.startswith("b3d33973")
    assert case.model.allow_hash_mismatch is False


def test_analytic_fixture_parses():
    case = parse_case(analytic())
    cand = case.candidates[0]
    assert cand.id == "planar-1"
    assert cand.source is Source.SYNTHETIC_FIXTURE
    assert cand.allowed_direction == "both"
    assert cand.a.body == "Iphalanx1" and cand.a.point_local_m == (0.025, 0.01, 0.0)
    assert cand.b.body == "Iphalanx2" and cand.b.point_local_m == (0.02, 0.01, 0.0)
    assert case.hardware.id == "synthetic-actuator-v0"
    assert case.hardware.source == "synthetic_test_only"
    assert case.hardware.speed_m_per_s is None
    assert case.hardware.max_push_N == 20.0 and case.hardware.max_pull_N == 20.0


def test_optional_keys_default():
    d = first()
    for k in ("pose_range", "tolerances"):
        d.pop(k, None)
    del d["scope"]["solver"], d["scope"]["exclusions"]
    case = parse_case(d)
    assert case.pose_range is None
    assert case.tolerances == Tolerances()
    assert case.scope.solver == "single"
    assert case.scope.exclusions == ()


def test_pose_range_kept_raw_and_expanded_after_the_explicit_poses():
    rng = {"base": "ref", "mode": "independent_grid",
           "vary": {"PIP_flex": {"start": 0, "stop": 10, "step": 5, "unit": "deg"}}}
    d = edited(first(), lambda d: d.update(pose_range=rng))
    case = parse_case(d)
    assert case.pose_range == rng and case.raw["pose_range"] == rng
    assert [p.id for p in case.poses] == ["ref", "grid-0001", "grid-0002", "grid-0003"]


def test_pose_range_is_validated_strictly():
    d = edited(first(), lambda d: d.update(pose_range={"coordinate": "PIP_flex", "start": 0}))
    expect(d, Reason.INVALID_INPUT, "pose_range.coordinate")


def test_solver_coupled_accepted():
    d = edited(first(), lambda d: d["scope"].update(solver="coupled"))
    assert parse_case(d).scope.solver == "coupled"


def test_rad_pose_unit_not_converted():
    d = edited(first(), lambda d: d["poses"][0].update(unit="rad", values={"PIP_flex": 0.5}))
    pose = parse_case(d).poses[0]
    assert pose.values_rad == {"PIP_flex": 0.5}
    assert pose.source_unit == "rad"


def test_pose_time_s_number_kept():
    d = edited(first(), lambda d: d["poses"][0].update(time_s=1.5))
    assert parse_case(d).poses[0].time_s == 1.5


# ---------------------------------------------------------------- strict JSON


@pytest.mark.parametrize(
    "text",
    [
        '{"a": NaN}',
        '{"a": Infinity}',
        '{"a": -Infinity}',
        '{"a": 1e999}',
        '{"a":1,"a":2}',
        '{"x": {"a":1,"a":2}}',
        '[{"a":1,"a":2}]',
        "{not json",
        "",
    ],
)
def test_rejects_nan_and_duplicate_keys(text):
    with pytest.raises(GripLabError) as ei:
        strict_json_loads(text)
    assert ei.value.reason == Reason.INVALID_INPUT


def test_strict_json_accepts_plain_json():
    assert strict_json_loads('{"a": [1, 2.5, null, true], "b": {"c": "d"}}') == {
        "a": [1, 2.5, None, True],
        "b": {"c": "d"},
    }


def test_load_case_rejects_nan_in_file(tmp_path):
    p = tmp_path / "c.json"
    p.write_text(
        FIRST.read_text(encoding="utf-8").replace('"force": [0.0, -1.0, 0.0]', '"force": [NaN, -1.0, 0.0]'),
        encoding="utf-8",
    )
    with pytest.raises(GripLabError) as ei:
        load_case(p)
    assert ei.value.reason == Reason.INVALID_INPUT


def test_load_case_missing_file(tmp_path):
    with pytest.raises(GripLabError) as ei:
        load_case(tmp_path / "nope.json")
    assert ei.value.reason == Reason.INVALID_INPUT


def test_non_object_top_level_rejected():
    expect([], Reason.INVALID_INPUT, None)


# ---------------------------------------------------------------- unknown / missing keys


def test_rejects_output_directory_key():
    d = edited(first(), lambda d: d.update(output_directory="out"))
    expect(d, Reason.INVALID_INPUT, "output_directory")


def test_unknown_top_level_key():
    expect(edited(first(), lambda d: d.update(bogus=1)), Reason.INVALID_INPUT, "bogus")


@pytest.mark.parametrize(
    "fn, field",
    [
        (lambda d: d["model"].update(x=1), "model.x"),
        (lambda d: d["poses"][0].update(x=1), "poses[0].x"),
        (lambda d: d["load"].update(x=1), "load.x"),
        (lambda d: d["scope"].update(x=1), "scope.x"),
        (lambda d: d["candidates"][0].update(x=1), "candidates[0].x"),
        (lambda d: d["candidates"][0]["a"].update(x=1), "candidates[0].a.x"),
        (lambda d: d["candidates"][0]["b"].update(x=1), "candidates[0].b.x"),
        (lambda d: d["hardware"].update(x=1), "hardware.x"),
        (lambda d: d["tolerances"].update(x=1), "tolerances.x"),
    ],
)
def test_unknown_nested_keys_rejected(fn, field):
    expect(edited(analytic(), fn), Reason.INVALID_INPUT, field)


@pytest.mark.parametrize("value", ["griplab-case/0.2", "", 1])
def test_schema_must_match(value):
    expect(edited(first(), lambda d: d.update(schema=value)), Reason.INVALID_INPUT, "schema")


@pytest.mark.parametrize(
    "key", ["schema", "case_id", "model", "poses", "load", "scope", "candidates", "hardware"]
)
def test_missing_top_level_key(key):
    d = first()
    del d[key]
    expect(d, Reason.MISSING_FIELD, key)


@pytest.mark.parametrize(
    "fn, field",
    [
        (lambda d: d["model"].pop("sha256"), "model.sha256"),
        (lambda d: d["model"].pop("allow_hash_mismatch"), "model.allow_hash_mismatch"),
        (lambda d: d["poses"][0].pop("unit"), "poses[0].unit"),
        (lambda d: d["poses"][0].pop("time_s"), "poses[0].time_s"),
        (lambda d: d["poses"][0].pop("values"), "poses[0].values"),
        (lambda d: d["load"].pop("force"), "load.force"),
        (lambda d: d["load"].pop("force_frame"), "load.force_frame"),
        (lambda d: d["scope"].pop("assist_fraction"), "scope.assist_fraction"),
        (lambda d: d["scope"].pop("human_contribution_Nm"), "scope.human_contribution_Nm"),
        (lambda d: d["candidates"][0].pop("source"), "candidates[0].source"),
        (lambda d: d["candidates"][0]["a"].pop("unit"), "candidates[0].a.unit"),
        (lambda d: d["candidates"][0]["b"].pop("body"), "candidates[0].b.body"),
        (lambda d: d["hardware"].pop("min_length"), "hardware.min_length"),
        (lambda d: d["hardware"].pop("speed"), "hardware.speed"),
    ],
)
def test_missing_nested_key(fn, field):
    expect(edited(analytic(), fn), Reason.MISSING_FIELD, field)


# ---------------------------------------------------------------- numeric strictness


@pytest.mark.parametrize("bad", [True, None])
def test_bool_or_null_in_load_point_is_non_finite(bad):
    d = edited(first(), lambda d: d["load"]["point_local"].__setitem__(1, bad))
    expect(d, Reason.NON_FINITE, "load.point_local[1]")


@pytest.mark.parametrize("bad", [True, False, None])
def test_bool_or_null_in_force_vector_is_non_finite(bad):
    d = edited(first(), lambda d: d["load"]["force"].__setitem__(0, bad))
    expect(d, Reason.NON_FINITE, "load.force[0]")


@pytest.mark.parametrize("bad", [True, None])
def test_bool_or_null_in_attachment_point_is_non_finite(bad):
    d = edited(analytic(), lambda d: d["candidates"][0]["b"]["point_local"].__setitem__(2, bad))
    expect(d, Reason.NON_FINITE, "candidates[0].b.point_local[2]")


@pytest.mark.parametrize("bad", [True, None])
def test_bool_or_null_pose_value_is_non_finite(bad):
    d = edited(first(), lambda d: d["poses"][0]["values"].__setitem__("PIP_flex", bad))
    expect(d, Reason.NON_FINITE, "poses[0].values.PIP_flex")


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -float("inf")])
def test_non_finite_floats_in_dict_input(bad):
    d = edited(first(), lambda d: d["poses"][0]["values"].__setitem__("PIP_flex", bad))
    expect(d, Reason.NON_FINITE, "poses[0].values.PIP_flex")
    d = edited(first(), lambda d: d["load"]["force"].__setitem__(2, bad))
    expect(d, Reason.NON_FINITE, "load.force[2]")


@pytest.mark.parametrize("bad", [True, None])
def test_bool_or_null_assist_fraction_is_non_finite(bad):
    d = edited(first(), lambda d: d["scope"].update(assist_fraction=bad))
    expect(d, Reason.NON_FINITE, "scope.assist_fraction")


def test_string_in_numeric_field_is_invalid_input():
    d = edited(first(), lambda d: d["load"]["force"].__setitem__(0, "1.0"))
    expect(d, Reason.INVALID_INPUT, "load.force[0]")


@pytest.mark.parametrize("vec", [[0.0, 1.0], [0.0, 1.0, 2.0, 3.0], "abc", {"x": 1}, None])
def test_vector_must_have_three_elements(vec):
    d = edited(first(), lambda d: d["load"].update(force=vec))
    expect(d, Reason.INVALID_INPUT, "load.force")


def test_unknown_units_carry_field():
    expect(
        edited(first(), lambda d: d["poses"][0].update(unit="grad")),
        Reason.UNIT_UNKNOWN,
        "poses[0].unit",
    )
    expect(
        edited(first(), lambda d: d["load"].update(point_unit="cm")),
        Reason.UNIT_UNKNOWN,
        "load.point_unit",
    )
    expect(
        edited(first(), lambda d: d["load"].update(force_unit="kN")),
        Reason.UNIT_UNKNOWN,
        "load.force_unit",
    )
    expect(
        edited(analytic(), lambda d: d["candidates"][0]["a"].update(unit="cm")),
        Reason.UNIT_UNKNOWN,
        "candidates[0].a.unit",
    )
    expect(
        edited(analytic(), lambda d: d["hardware"].update(length_unit="cm")),
        Reason.UNIT_UNKNOWN,
        "hardware.length_unit",
    )
    expect(
        edited(analytic(), lambda d: d["hardware"].update(force_unit="lbf")),
        Reason.UNIT_UNKNOWN,
        "hardware.force_unit",
    )


def test_mm_attachment_converted():
    d = edited(analytic(), lambda d: d["candidates"][0]["a"].update(point_local=[25, 10, 0], unit="mm"))
    assert parse_case(d).candidates[0].a.point_local_m == (0.025, 0.01, 0.0)


def test_zero_force_component_stays_zero():
    d = edited(first(), lambda d: d["load"].update(force=[0, 0, -1]))
    f = parse_case(d).load.force_N
    assert f == (0.0, 0.0, -1.0)
    assert all(isinstance(x, float) for x in f)
    assert math.copysign(1.0, f[0]) > 0  # +0.0, not -0.0


# ---------------------------------------------------------------- frame


def test_body_force_frame_accepted():
    d = edited(first(), lambda d: d["load"].update(force_frame="Iphalanx3"))
    assert parse_case(d).load.force_frame == "Iphalanx3"


@pytest.mark.parametrize("bad", ["", "   ", 5, None, ["ground"]])
def test_bad_force_frame_rejected(bad):
    d = edited(first(), lambda d: d["load"].update(force_frame=bad))
    expect(d, Reason.FRAME_UNSUPPORTED, "load.force_frame")


# ---------------------------------------------------------------- scope


def test_target_not_in_demand_rejected():
    d = edited(first(), lambda d: d["scope"].update(target_coordinates=["PIP_flex", "thumb_abd"]))
    expect(d, Reason.INVALID_INPUT, "scope.target_coordinates")


@pytest.mark.parametrize("bad", [-0.01, 1.01, 2, -1])
def test_assist_fraction_out_of_range(bad):
    d = edited(first(), lambda d: d["scope"].update(assist_fraction=bad))
    expect(d, Reason.INVALID_INPUT, "scope.assist_fraction")


@pytest.mark.parametrize("ok", [0, 0.0, 1, 0.5])
def test_assist_fraction_bounds_accepted(ok):
    d = edited(first(), lambda d: d["scope"].update(assist_fraction=ok))
    assert parse_case(d).scope.assist_fraction == float(ok)


def test_invalid_solver_rejected():
    d = edited(first(), lambda d: d["scope"].update(solver="magic"))
    expect(d, Reason.INVALID_INPUT, "scope.solver")


def test_human_contribution_null_stays_none_and_zero_stays_zero():
    d = edited(
        first(),
        lambda d: d["scope"].update(
            target_coordinates=["MCP2_flex", "PIP_flex"],
            human_contribution_Nm={"PIP_flex": None, "MCP2_flex": 0},
        ),
    )
    hc = parse_case(d).scope.human_contribution_Nm
    assert hc["PIP_flex"] is None
    assert hc["MCP2_flex"] == 0.0 and isinstance(hc["MCP2_flex"], float)


def test_human_contribution_bool_is_non_finite():
    d = edited(first(), lambda d: d["scope"].update(human_contribution_Nm={"PIP_flex": True}))
    expect(d, Reason.NON_FINITE, "scope.human_contribution_Nm.PIP_flex")


def test_coordinate_lists_must_be_string_lists():
    d = edited(first(), lambda d: d["scope"].update(demand_coordinates=["PIP_flex", 3]))
    expect(d, Reason.INVALID_INPUT, "scope.demand_coordinates[1]")


# ---------------------------------------------------------------- duplicates / candidates


def test_duplicate_pose_ids_rejected():
    def dup(d):
        d["poses"].append(copy.deepcopy(d["poses"][0]))

    expect(edited(first(), dup), Reason.INVALID_INPUT, "poses[1].id")


def test_duplicate_candidate_ids_rejected():
    def dup(d):
        d["candidates"].append(copy.deepcopy(d["candidates"][0]))

    expect(edited(analytic(), dup), Reason.INVALID_INPUT, "candidates[1].id")


def test_bad_allowed_direction_and_source():
    expect(
        edited(analytic(), lambda d: d["candidates"][0].update(allowed_direction="sideways")),
        Reason.INVALID_INPUT,
        "candidates[0].allowed_direction",
    )
    expect(
        edited(analytic(), lambda d: d["candidates"][0].update(source="made_up")),
        Reason.INVALID_INPUT,
        "candidates[0].source",
    )


@pytest.mark.parametrize("direction", ["push", "pull", "both"])
def test_allowed_directions_accepted(direction):
    d = edited(analytic(), lambda d: d["candidates"][0].update(allowed_direction=direction))
    assert parse_case(d).candidates[0].allowed_direction == direction


def test_empty_id_rejected():
    expect(edited(first(), lambda d: d["poses"][0].update(id="")), Reason.INVALID_INPUT, "poses[0].id")


# ---------------------------------------------------------------- hardware


def test_hardware_mm_converted_and_consistency():
    hw = parse_case(analytic()).hardware
    assert hw.min_length_m == 0.020
    assert hw.max_length_m == 0.070
    assert hw.stroke_m == 0.050
    d = edited(analytic(), lambda d: d["hardware"].update(stroke=60))
    expect(d, Reason.INVALID_INPUT, "hardware.stroke")


def test_stroke_equal_to_travel_accepted():
    d = edited(analytic(), lambda d: d["hardware"].update(min_length=20, max_length=70, stroke=50))
    assert parse_case(d).hardware.stroke_m == 0.05


def test_min_length_above_max_rejected():
    d = edited(analytic(), lambda d: d["hardware"].update(min_length=80, max_length=70, stroke=None))
    expect(d, Reason.INVALID_INPUT, "hardware.min_length")


@pytest.mark.parametrize("key", ["max_push", "max_pull", "min_length", "max_length", "stroke", "speed"])
def test_negative_hardware_value_rejected(key):
    d = edited(analytic(), lambda d: d["hardware"].update({key: -1}))
    expect(d, Reason.INVALID_INPUT, f"hardware.{key}")


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_non_finite_hardware_rating_rejected(bad):
    d = edited(analytic(), lambda d: d["hardware"].update(max_push=bad))
    expect(d, Reason.INVALID_INPUT, "hardware.max_push")


def test_null_rating_stays_none():
    def nullify(d):
        for k in ("max_push", "max_pull", "min_length", "max_length", "stroke", "speed"):
            d["hardware"][k] = None

    hw = parse_case(edited(analytic(), nullify)).hardware
    assert hw.max_push_N is None and hw.max_pull_N is None
    assert hw.min_length_m is None and hw.max_length_m is None
    assert hw.stroke_m is None and hw.speed_m_per_s is None


def test_zero_rating_stays_zero():
    d = edited(analytic(), lambda d: d["hardware"].update(max_pull=0))
    hw = parse_case(d).hardware
    assert hw.max_pull_N == 0.0 and hw.max_pull_N is not None


def test_bool_hardware_value_is_non_finite():
    d = edited(analytic(), lambda d: d["hardware"].update(max_push=True))
    expect(d, Reason.NON_FINITE, "hardware.max_push")


def test_hardware_speed_m_per_s_needs_unit():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=0.02, speed_unit="m/s"))
    assert parse_case(d).hardware.speed_m_per_s == 0.02


def test_hardware_speed_mm_per_s_is_converted_once():
    d = edited(
        analytic(),
        lambda d: d["hardware"].update(speed=10, speed_unit="mm/s", length_unit="mm"),
    )
    case = parse_case(d)
    assert case.hardware.speed_m_per_s == 0.01
    assert case.raw["hardware"]["speed"] == 10 and case.raw["hardware"]["speed_unit"] == "mm/s"


def test_hardware_speed_nine_mm_per_s_is_exactly_0_009():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=9, speed_unit="mm/s"))
    assert parse_case(d).hardware.speed_m_per_s == 0.009


@pytest.mark.parametrize("bad_unit", [5, ["mm/s"], "km/h"])
def test_hardware_speed_bad_unit_is_unit_unknown_with_field(bad_unit):
    d = edited(analytic(), lambda d: d["hardware"].update(speed=10, speed_unit=bad_unit))
    expect(d, Reason.UNIT_UNKNOWN, "hardware.speed_unit")


def test_hardware_speed_without_unit_rejected():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=10))
    expect(d, Reason.MISSING_FIELD, "hardware.speed_unit")


def test_hardware_speed_unknown_unit_rejected():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=10, speed_unit="km/h"))
    expect(d, Reason.UNIT_UNKNOWN, "hardware.speed_unit")


def test_hardware_null_speed_needs_no_unit():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=None))
    assert parse_case(d).hardware.speed_m_per_s is None


def test_candidate_source_reference_rejected():
    d = edited(analytic(), lambda d: d["candidates"][0].update(source="reference"))
    expect(d, Reason.INVALID_INPUT, "candidates[0].source")


@pytest.mark.parametrize("src", ["synthetic_fixture", "computed"])
def test_candidate_source_other_labels_accepted(src):
    d = edited(analytic(), lambda d: d["candidates"][0].update(source=src))
    assert parse_case(d).candidates[0].source.value == src


def test_stroke_above_max_length_rejected_when_min_length_null():
    d = edited(analytic(), lambda d: d["hardware"].update(min_length=None, max_length=70, stroke=80))
    expect(d, Reason.INVALID_INPUT, "hardware.stroke")


def test_stroke_within_max_length_accepted_when_min_length_null():
    d = edited(analytic(), lambda d: d["hardware"].update(min_length=None, max_length=70, stroke=60))
    assert parse_case(d).hardware.stroke_m == 0.06


_SHA = "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa"


@pytest.mark.parametrize("key", ["sha256", "reference_sha256"])
@pytest.mark.parametrize("bad", ["abc", "z" * 64, _SHA + "0", "", " " + _SHA[1:]])
def test_malformed_sha256_rejected(key, bad):
    d = edited(first(), lambda d: d["model"].update({key: bad}))
    expect(d, Reason.INVALID_INPUT, f"model.{key}")


@pytest.mark.parametrize("key", ["sha256", "reference_sha256"])
def test_sha256_whitespace_policy_matches_environment_normaliser(key):
    from griplab.osim.environment import normalise_sha256

    padded = " \t" + _SHA.upper() + "\n "
    d = edited(first(), lambda d: d["model"].update({key: padded}))
    assert getattr(parse_case(d).model, key) == normalise_sha256(padded) == _SHA


@pytest.mark.parametrize("key", ["sha256", "reference_sha256"])
def test_sha256_is_lowercased_and_null_allowed(key):
    d = edited(first(), lambda d: d["model"].update({key: _SHA.upper()}))
    assert getattr(parse_case(d).model, key) == _SHA
    d = edited(first(), lambda d: d["model"].update({key: None}))
    assert getattr(parse_case(d).model, key) is None


@pytest.mark.parametrize("name", ["step_abs_Nm", "step_rel", "residual_Nm", "min_separation_m"])
def test_huge_int_tolerance_is_a_clean_error(name):
    with pytest.raises(GripLabError) as e:
        Tolerances(**{name: 10**400})
    assert e.value.reason == Reason.INVALID_INPUT and e.value.field == f"tolerances.{name}"


def test_huge_int_tolerance_in_case_file_is_a_clean_error():
    # json parses 10**400 as an int; _num's float() overflow is reported as NON_FINITE there.
    d = edited(first(), lambda d: d.update(tolerances={"residual_Nm": 10**400}))
    with pytest.raises(GripLabError) as e:
        parse_case(d)
    assert e.value.field == "tolerances.residual_Nm"
    assert e.value.reason == Reason.NON_FINITE


def test_huge_int_in_steps_is_a_clean_error():
    with pytest.raises(GripLabError) as e:
        Tolerances(steps_rad=(10**400, 1e-6))
    assert e.value.reason == Reason.INVALID_INPUT and e.value.field == "tolerances.steps_rad"


# ---------------------------------------------------------------- tolerances


def test_tolerances_override_and_defaults():
    d = edited(first(), lambda d: d.update(tolerances={"residual_Nm": 1e-3, "steps_rad": [1e-4, 2e-5]}))
    t = parse_case(d).tolerances
    assert t.residual_Nm == 1e-3
    assert t.steps_rad == (1e-4, 2e-5)
    assert t.step_abs_Nm == 1e-6 and t.step_rel == 1e-4
    assert t.min_separation_m == 1e-6 and t.near_zero_R_m_per_rad == 1e-6
    assert Tolerances().steps_rad == (1e-5, 5e-6)


def test_unknown_tolerance_key_rejected():
    d = edited(first(), lambda d: d.update(tolerances={"residual": 1}))
    expect(d, Reason.INVALID_INPUT, "tolerances.residual")


def test_bad_tolerance_values_rejected():
    expect(
        edited(first(), lambda d: d.update(tolerances={"steps_rad": [1e-5]})),
        Reason.INVALID_INPUT,
        "tolerances.steps_rad",
    )
    expect(
        edited(first(), lambda d: d.update(tolerances={"residual_Nm": True})),
        Reason.NON_FINITE,
        "tolerances.residual_Nm",
    )
    expect(
        edited(first(), lambda d: d.update(tolerances={"step_rel": -1})),
        Reason.INVALID_INPUT,
        "tolerances.step_rel",
    )


@pytest.mark.parametrize(
    "name", ["step_abs_Nm", "step_rel", "residual_Nm", "min_separation_m", "near_zero_R_m_per_rad"]
)
@pytest.mark.parametrize("bad", [0, 0.0, -1e-9])
def test_scalar_tolerance_must_be_strictly_positive(name, bad):
    d = edited(first(), lambda d: d.update(tolerances={name: bad}))
    expect(d, Reason.INVALID_INPUT, f"tolerances.{name}")


@pytest.mark.parametrize("name", ["step_abs_Nm", "step_rel", "residual_Nm"])
def test_scalar_tolerance_small_positive_accepted(name):
    d = edited(first(), lambda d: d.update(tolerances={name: 1e-12}))
    assert getattr(parse_case(d).tolerances, name) == 1e-12


@pytest.mark.parametrize("steps", [[0, 0], [1e-5, 0], [0, 1e-5], [-1e-5, -5e-6]])
def test_steps_must_be_positive(steps):
    d = edited(first(), lambda d: d.update(tolerances={"steps_rad": steps}))
    expect(d, Reason.INVALID_INPUT, "tolerances.steps_rad")


@pytest.mark.parametrize("steps", [[1e-5, 1e-5], [5e-6, 1e-5]])
def test_fine_step_must_be_smaller_than_coarse(steps):
    d = edited(first(), lambda d: d.update(tolerances={"steps_rad": steps}))
    expect(d, Reason.INVALID_INPUT, "tolerances.steps_rad")


def test_steps_non_finite_rejected():
    d = edited(first(), lambda d: d.update(tolerances={"steps_rad": [1e-5, None]}))
    expect(d, Reason.NON_FINITE, "tolerances.steps_rad[1]")


def test_empty_poses_rejected():
    expect(edited(first(), lambda d: d.update(poses=[])), Reason.INVALID_INPUT, "poses")


def test_pose_with_empty_values_rejected():
    def empty(d):
        d["poses"][0]["values"] = {}

    expect(edited(first(), empty), Reason.INVALID_INPUT, "poses[0].values")


@pytest.mark.parametrize("key", ["demand_coordinates", "target_coordinates"])
def test_empty_coordinate_lists_rejected(key):
    d = edited(first(), lambda d: d["scope"].update({key: []}))
    expect(d, Reason.INVALID_INPUT, f"scope.{key}")


@pytest.mark.parametrize("key", ["demand_coordinates", "target_coordinates"])
def test_duplicate_coordinates_rejected(key):
    d = edited(first(), lambda d: d["scope"].update({key: ["PIP_flex", "PIP_flex"]}))
    expect(d, Reason.INVALID_INPUT, f"scope.{key}")


def test_human_contribution_key_must_be_a_target_coordinate():
    d = edited(first(), lambda d: d["scope"].update(human_contribution_Nm={"thumb_abd": 0.1}))
    expect(d, Reason.INVALID_INPUT, "scope.human_contribution_Nm.thumb_abd")


# ---------------------------------------------------------------- raw / model path


def test_raw_snapshot_is_original_dict():
    data = first()
    snapshot = copy.deepcopy(data)
    case = parse_case(data, base_dir=Path("/somewhere"))
    assert case.raw == data
    assert data == snapshot  # input not mutated
    assert case.raw is not data


def test_relative_model_path_resolves_against_case_file(tmp_path, monkeypatch):
    sub = tmp_path / "sub"
    sub.mkdir()
    elsewhere = tmp_path / "cwd"
    elsewhere.mkdir()
    d = first()
    d["model"]["path"] = "../m.osim"
    case_file = sub / "case.json"
    case_file.write_text(json.dumps(d), encoding="utf-8")
    monkeypatch.chdir(elsewhere)
    case = load_case(case_file)
    assert Path(case.model.path) == (tmp_path / "m.osim").resolve()
    assert case.raw["model"]["path"] == "../m.osim"


def test_model_path_kept_as_written_without_base_dir():
    d = edited(first(), lambda d: d["model"].update(path="rel/m.osim"))
    assert parse_case(d).model.path == "rel/m.osim"


def test_absolute_model_path_unchanged(tmp_path):
    absolute = str((tmp_path / "m.osim").resolve())
    d = edited(first(), lambda d: d["model"].update(path=absolute))
    assert parse_case(d, base_dir=tmp_path / "x").model.path == absolute


def test_model_block_types():
    expect(
        edited(first(), lambda d: d["model"].update(allow_hash_mismatch="no")),
        Reason.INVALID_INPUT,
        "model.allow_hash_mismatch",
    )
    expect(edited(first(), lambda d: d["model"].update(path=5)), Reason.INVALID_INPUT, "model.path")


def test_nullable_blocks_and_empty_candidates():
    d = first()
    d["load"] = None
    case = parse_case(d)
    assert case.load is None and case.hardware is None and case.candidates == ()


def test_error_is_griplab_error_with_message():
    with pytest.raises(GripLabError) as ei:
        parse_case(edited(first(), lambda d: d["poses"][0].update(unit="grad")))
    assert "grad" in ei.value.message


# ---------------------------------------------------------------- decode-failure wrapping


def test_strict_json_wraps_huge_integer():
    with pytest.raises(GripLabError) as ei:
        strict_json_loads('{"a": ' + "9" * 5000 + "}")
    assert ei.value.reason == Reason.INVALID_INPUT


def test_strict_json_wraps_deep_nesting():
    with pytest.raises(GripLabError) as ei:
        strict_json_loads("[" * 100000)
    assert ei.value.reason == Reason.INVALID_INPUT


def test_strict_json_hook_error_not_rewrapped():
    with pytest.raises(GripLabError) as ei:
        strict_json_loads('{"a": NaN}')
    assert "NaN" in ei.value.message  # our own message, not a generic wrapper


@pytest.mark.parametrize("bad", [[], [1, 2], "x", None, 5])
def test_human_contribution_must_be_object(bad):
    d = edited(first(), lambda d: d["scope"].update(human_contribution_Nm=bad))
    expect(d, Reason.INVALID_INPUT, "scope.human_contribution_Nm")


@pytest.mark.parametrize("bad", [[], [1], 5, "x", True])
def test_pose_range_must_be_object_or_null(bad):
    d = edited(first(), lambda d: d.update(pose_range=bad))
    expect(d, Reason.INVALID_INPUT, "pose_range")


# ------------------------------------------- Tolerances validated at construction


@pytest.mark.parametrize(
    "kwargs, field_path",
    [
        ({"residual_Nm": 0}, "tolerances.residual_Nm"),
        ({"step_abs_Nm": -1e-9}, "tolerances.step_abs_Nm"),
        ({"step_rel": float("nan")}, "tolerances.step_rel"),
        ({"min_separation_m": float("inf")}, "tolerances.min_separation_m"),
        ({"near_zero_R_m_per_rad": True}, "tolerances.near_zero_R_m_per_rad"),
        ({"residual_Nm": None}, "tolerances.residual_Nm"),
        ({"steps_rad": (5e-6, 1e-5)}, "tolerances.steps_rad"),
        ({"steps_rad": (1e-5, 1e-5)}, "tolerances.steps_rad"),
        ({"steps_rad": (1e-5, 0.0)}, "tolerances.steps_rad"),
        ({"steps_rad": (1e-5, float("nan"))}, "tolerances.steps_rad"),
        ({"steps_rad": (1e-5,)}, "tolerances.steps_rad"),
    ],
)
def test_tolerances_validated_at_direct_construction(kwargs, field_path):
    with pytest.raises(GripLabError) as e:
        Tolerances(**kwargs)
    assert e.value.reason is Reason.INVALID_INPUT
    assert e.value.field == field_path


def test_tolerances_defaults_and_small_positive_construct():
    assert Tolerances().steps_rad == (1e-5, 5e-6)
    t = Tolerances(step_abs_Nm=1e-300, step_rel=1e-300, steps_rad=(2e-5, 1e-5))
    assert t.step_abs_Nm == 1e-300 and t.steps_rad == (2e-5, 1e-5)


@pytest.mark.parametrize("t", [0, 0.0, 2.5, None])
def test_pose_time_s_zero_positive_and_null_accepted(t):
    d = edited(first(), lambda d: d["poses"][0].update(time_s=t))
    assert parse_case(d).poses[0].time_s == t


@pytest.mark.parametrize("t", [-1.0, -1e-9, -3])
def test_pose_time_s_negative_rejected(t):
    d = edited(first(), lambda d: d["poses"][0].update(time_s=t))
    with pytest.raises(GripLabError) as e:
        parse_case(d)
    assert e.value.reason is Reason.INVALID_INPUT
    assert e.value.field == "poses[0].time_s"


def test_enormous_int_tolerance_does_not_crash_on_repr():
    with pytest.raises(GripLabError) as e:
        Tolerances(residual_Nm=10**5000)
    assert e.value.reason == Reason.INVALID_INPUT and e.value.field == "tolerances.residual_Nm"


def test_hardware_speed_unit_validated_even_when_speed_null():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=None, speed_unit="furlong"))
    expect(d, Reason.UNIT_UNKNOWN, "hardware.speed_unit")


def test_hardware_valid_speed_unit_with_null_speed_accepted():
    d = edited(analytic(), lambda d: d["hardware"].update(speed=None, speed_unit="mm/s"))
    assert parse_case(d).hardware.speed_m_per_s is None


# ------------------------------------------- pose-independent candidate/scope errors (I1, M2)


def test_single_solver_with_two_targets_and_candidates_is_rejected_at_parse():
    def two_targets(d):
        d["scope"]["target_coordinates"] = ["MCP2_flex", "PIP_flex"]
        d["scope"]["human_contribution_Nm"] = {"MCP2_flex": 0.0, "PIP_flex": 0.0}

    expect(edited(analytic(), two_targets), Reason.UNSUPPORTED_SCOPE, "scope.solver")


def test_load_only_case_with_two_targets_still_parses():
    def two_targets(d):
        d["scope"]["target_coordinates"] = ["MCP2_flex", "PIP_flex"]
        d["scope"]["human_contribution_Nm"] = {"MCP2_flex": 0.0, "PIP_flex": 0.0}
        d["candidates"] = []

    assert len(parse_case(edited(analytic(), two_targets)).scope.target_coordinates) == 2


def test_candidate_with_both_ends_on_one_body_is_rejected_at_parse():
    def same_body(d):
        d["candidates"][0]["b"]["body"] = d["candidates"][0]["a"]["body"]

    expect(edited(analytic(), same_body), Reason.SAME_BODY, "candidates[0].b.body")
