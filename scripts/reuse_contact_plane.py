"""Carry a measured contact correction onto fresh tag registration at the same station."""
import argparse
from pathlib import Path

import numpy as np
import yaml
from doodle_ur7e.core import transform


def read_verified(path):
    plane = yaml.safe_load(path.read_text())
    if plane.get('verified') is not True or plane.get('synthetic') is not False or plane.get('environment') == 'isaac':
        raise ValueError(f'expected a verified hardware plane: {path}')
    return plane


def reuse(registration_path, contact_path):
    current = read_verified(registration_path)
    contact = read_verified(contact_path)
    previous = read_verified(Path(contact['registered_plane_file']))
    if 'contact_height_adjustment_m' in current or 'contact_height_adjustment_m' in previous:
        raise ValueError('expected original, unadjusted registrations')
    for key in ('reference_plane_file', 'base_frame', 'paper_size'):
        if current[key] != previous[key] or contact[key] != previous[key]:
            raise ValueError(f'different station references: {key}')
    if (contact['captured_unix'] != previous['captured_unix']
            or contact['quaternion'] != previous['quaternion']
            or current['measured_vertical_clearance_m'] != previous['measured_vertical_clearance_m']):
        raise ValueError('previous contact plane or current start clearance differs from its reference')
    # The reference file can be replaced in place. Its two registrations must
    # still lie on the same measured plane, even if the tag XY and heading moved.
    old_tf = transform(previous['position'], previous['quaternion'])
    new_tf = transform(current['position'], current['quaternion'])
    normal = old_tf[:3, 2]
    if (not np.allclose(normal, new_tf[:3, 2], atol=1e-9, rtol=0)
            or abs((new_tf[:3, 3] - old_tf[:3, 3]) @ normal) > 1e-9):
        raise ValueError('registered support planes differ')
    gap = float(contact['measured_vertical_clearance_m'])
    dz = float(contact['contact_height_adjustment_m'])
    if not np.isfinite(gap) or gap <= 0 or not np.isclose(dz, -gap, atol=1e-9, rtol=0):
        raise ValueError('correction must match the previously measured low-pose gap')
    displacement = np.asarray(contact['position']) - previous['position']
    if not np.allclose(displacement, [0., 0., dz], atol=1e-9, rtol=0):
        raise ValueError('previous correction must be a single vertical translation')
    position = list(current['position'])
    position[2] += dz
    return dict(current, position=position, contact_height_adjustment_m=dz,
                registered_plane_file=str(registration_path), contact_reference_file=str(contact_path),
                reference_clearance_m=current['measured_vertical_clearance_m'],
                measured_vertical_clearance_m=gap, measurement_tip_base_m=contact['measurement_tip_base_m'],
                verification_method='Reused the measured low-pose gap from the contact reference on the same support.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--registration', type=Path, required=True)
    parser.add_argument('--contact-reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plane = reuse(args.registration, args.contact_reference)
    with args.output.open('x') as stream:
        yaml.safe_dump(plane, stream)
