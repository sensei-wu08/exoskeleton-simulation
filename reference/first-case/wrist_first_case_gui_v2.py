# -*- coding: ascii -*-
"""Run inside the OpenSim GUI scripting shell, not system Python.
External-load-only teaching case. Original model is not modified.
The contact point is a candidate, not validated skin/cup contact.
OpenSim integration must be verified on the user's installation.
"""
import math
import os
import datetime
import tempfile


def json_text(value):
    # Small dependency-free encoder for this script's ASCII result data.
    if value is None:
        return 'null'
    if value is True:
        return 'true'
    if value is False:
        return 'false'
    if isinstance(value, str):
        escaped = []
        for char in value:
            if char == '"' or char == '\\':
                escaped.append('\\' + char)
            elif ord(char) < 32 or ord(char) > 126:
                escaped.append('\\u%04x' % ord(char))
            else:
                escaped.append(char)
        return '"' + ''.join(escaped) + '"'
    if isinstance(value, (int, float)):
        if value != value or abs(value) == float('inf'):
            raise ValueError('Non-finite JSON value')
        return repr(value)
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(json_text(v) for v in value) + ']'
    if isinstance(value, dict):
        return '{\n' + ',\n'.join(json_text(k) + ': ' + json_text(value[k]) for k in sorted(value)) + '\n}'
    raise TypeError('Unsupported result type')


def write_text(path, text):
    handle = open(path, 'w')
    try:
        handle.write(text)
    finally:
        handle.close()


def jacobian_columns(point_function, q, step):
    if step <= 0:
        raise ValueError('Derivative step must be positive')
    columns = []
    for i in range(len(q)):
        plus = list(q)
        minus = list(q)
        plus[i] += step
        minus[i] -= step
        a = point_function(plus)
        b = point_function(minus)
        columns.append([(a[k] - b[k]) / (2.0 * step) for k in range(3)])
    return columns


def holding_torques(columns, force):
    return [-sum(col[k] * force[k] for k in range(3)) for col in columns]


def run_case():
    if 'getCurrentModel' not in globals() or 'modeling' not in globals():
        raise RuntimeError('Run this file in the OpenSim GUI ScriptingShell Window.')
    original = getCurrentModel()
    if str(original.getName()) != 'Wrist_Model':
        raise RuntimeError('Select the original Wrist_Model first, then run again.')
    m = modeling.Model(original)
    pose = [('elbow_flexion', 0.0), ('pro_sup', 0.0),
            ('MCP2_lateral', 0.0), ('MCP2_flex', 30.0),
            ('PIP_flex', 45.0), ('DIP_flex', 20.0),
            ('thumb_abd', 0.0), ('thumb_flex', 0.0),
            ('deviation', 0.0), ('flexion', 0.0)]
    names = ['MCP2_flex', 'PIP_flex', 'DIP_flex']
    q0 = [math.radians(dict(pose)[n]) for n in names]
    local = (0.001614, -0.023009, 0.004969)
    force = (0.0, -1.0, 0.0)
    coordinates = m.getCoordinateSet()
    for name, degrees in pose:
        coordinates.get(name).setDefaultValue(math.radians(degrees))
    body = m.getBodySet().get('Iphalanx3')
    local_vector = modeling.Vec3(local[0], local[1], local[2])
    marker = modeling.Marker('CASE_CONTACT_CANDIDATE', body, local_vector)
    m.addMarker(marker)
    m.setName('Wrist_FirstCase_Preview')
    state = m.initSystem()

    def position(q):
        desired = dict((n, math.radians(v)) for n, v in pose)
        desired.update(dict(zip(names, q)))
        for name, degrees in pose:
            coordinates.get(name).setValue(state, desired[name], False)
        m.assemble(state)
        for name, degrees in pose:
            if abs(coordinates.get(name).getValue(state) - desired[name]) > 1e-8:
                raise RuntimeError('Pose mismatch after assembly: ' + name)
        m.realizePosition(state)
        point = body.findStationLocationInGround(state, local_vector)
        values = [point.get(k) for k in range(3)]
        if any(v != v or abs(v) == float('inf') for v in values):
            raise RuntimeError('Non-finite point position')
        return values

    ground = position(q0)
    # Position from the user's successful coordinate transformation.
    reference = (0.08301593223211562, 0.6217045645128026,
                 0.1398503476908885)
    position_error = max(abs(ground[k] - reference[k]) for k in range(3))
    if position_error > 1e-6:
        raise RuntimeError('Point differs from recorded pose by %.9g m; stop and inspect model/pose.' % position_error)
    coarse = jacobian_columns(position, q0, 1e-5)
    fine = jacobian_columns(position, q0, 5e-6)
    tau = holding_torques(fine, force)
    tau_coarse = holding_torques(coarse, force)
    errors = [abs(tau[i] - tau_coarse[i]) for i in range(3)]
    stable = all(errors[i] <= 1e-6 + 1e-4 * abs(tau[i]) for i in range(3))
    zero = holding_torques(fine, (0.0, 0.0, 0.0))
    doubled = holding_torques(fine, (0.0, -2.0, 0.0))
    reversed_load = holding_torques(fine, (0.0, 1.0, 0.0))
    if not stable:
        raise RuntimeError('Finite-difference step check failed; do not accept torques.')
    position(q0)
    parent = os.path.join(os.path.expanduser('~'), 'Documents', 'OpenSim', 'FirstCase')
    if not os.path.isdir(parent):
        os.makedirs(parent)
    root = tempfile.mkdtemp(prefix=datetime.datetime.now().strftime('%Y%m%d-%H%M%S') + '-', dir=parent)
    preview = os.path.join(root, 'first_case_preview.osim')
    saved = getattr(m, 'print')(preview)
    if saved is False or not os.path.isfile(preview) or os.path.getsize(preview) == 0:
        raise RuntimeError('Preview model export failed; no success claimed.')
    result = {
        'status': 'PROVISIONAL: contact location and independent moment balance not yet verified',
        'method': 'central-difference point Jacobian; tau_hold = -J_transpose * F',
        'original_model_name': str(original.getName()),
        'pose_degrees': dict(pose), 'contact_body': 'Iphalanx3',
        'contact_point_local_m': local, 'contact_point_ground_m': ground,
        'force_ground_N': force, 'coordinate_order': names,
        'jacobian_columns_m_per_rad': fine,
        'holding_torques_Nm': tau,
        'step_check_absolute_torque_difference_Nm': errors,
        'step_check_pass': stable, 'recorded_position_error_m': position_error,
        'zero_force_torques_Nm': zero, 'double_force_torques_Nm': doubled,
        'reverse_force_torques_Nm': reversed_load,
        'excluded': ['hand weight', 'inertia', 'muscle force', 'passive force', 'cup contact solver'],
        'note': 'Force scaling/sign checks use the same Jacobian and are not independent physical validation.'
    }
    write_text(os.path.join(root, 'first_case_results.json'), json_text(result))
    csv_lines = ['coordinate,hold_torque_Nm,step_check_difference_Nm,status\n']
    for i, name in enumerate(names):
        csv_lines.append('%s,%.12g,%.12g,provisional\n' % (name, tau[i], errors[i]))
    write_text(os.path.join(root, 'first_case_torques.csv'), ''.join(csv_lines))
    write_text(os.path.join(root, 'README.txt'), 'PROVISIONAL educational external-load-only static balance.\n'
                'Open first_case_preview.osim and inspect marker CASE_CONTACT_CANDIDATE.\n'
                'Use the same geometry search path as the original WristModel.\n'
                'Do not press Simulate. All body masses/inertias in the source are zero.\n'
                'No force component is added; the script projects the specified force mathematically.\n'
                'CSV/JSON hold torques are not muscle forces, motor torques or validated cup loads.\n'
                'Contact approval and independent moment balance remain required.\n')
    print('')
    print('FIRST CASE: PROVISIONAL EXTERNAL-LOAD-ONLY RESULTS')
    for i, name in enumerate(names):
        print('%s : %+.9f N m' % (name, tau[i]))
    print('Finite-difference step check: PASS')
    print('Contact location and independent moment balance: NOT YET VERIFIED')
    print('Original GUI model unchanged. No simulation was run.')
    print('RESULT FOLDER: ' + root)
    print('OPEN PREVIEW: ' + preview)
    return result


if 'getCurrentModel' in globals():
    first_case_result = run_case()
