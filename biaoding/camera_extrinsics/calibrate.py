#!/usr/bin/env python3
"""Camera optical frame -> body frame. All lengths in metres."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def solve(board, pixels, K, D, T_body_board, max_error=2.0):
    board = np.asarray(board, np.float64)
    pixels = np.asarray(pixels, np.float64)
    if len(board) < 6 or pixels.shape != (len(board), 2):
        raise ValueError('Need at least 6 paired points')
    if not np.isfinite(board).all() or not np.isfinite(pixels).all():
        raise ValueError('Nonfinite points')
    if np.linalg.matrix_rank(board[:, :2] - board[:, :2].mean(0)) < 2:
        raise ValueError('Points must span both grid directions')
    if np.ptp(board[:, 2]) > 1e-8 or abs(board[0, 2]) > 1e-8:
        raise ValueError('Board points must have z=0')
    solutions = cv2.solvePnPGeneric(board, pixels, K, D, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for rv, tv in zip(solutions[1], solutions[2]):
        ok, rv, tv = cv2.solvePnP(board, pixels, K, D, rv.copy(), tv.copy(),
                                True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        R = cv2.Rodrigues(rv)[0]
        if np.any((board @ R.T + tv.reshape(1, 3))[:, 2] <= 0):
            continue
        T_camera_board = np.eye(4)
        T_camera_board[:3, :3] = R
        T_camera_board[:3, 3] = tv.ravel()
        T_body_camera = T_body_board @ np.linalg.inv(T_camera_board)
        # Camera must be above the board plane (board +z is up).
        camera_in_board = np.linalg.inv(T_camera_board)[:3, 3]
        if camera_in_board[2] <= 0:
            continue
        projected = cv2.projectPoints(board, rv, tv, K, D)[0].reshape(-1, 2)
        errors = np.linalg.norm(projected - pixels, axis=1)
        candidates.append((float(np.sqrt(np.mean(errors**2))), T_body_camera,
                           projected, errors))
    candidates.sort(key=lambda x: x[0])
    if not candidates:
        raise ValueError('No physical solution: check grid axes, point order and intrinsics')
    best = candidates[0]
    if best[0] > max_error:
        raise ValueError('Reprojection RMSE %.3f px exceeds threshold %.3f' % (best[0], max_error))
    return best, candidates


def pick(image, indices):
    # Display resized image, but return coordinates in original resolution.
    scale = min(1., 1400. / image.shape[1], 850. / image.shape[0])
    points = []
    def callback(event, x, y, flags, unused):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < len(indices):
            points.append([x / scale, y / scale])
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()
    cv2.namedWindow('Select grid intersections')
    cv2.setMouseCallback('Select grid intersections', callback)
    while True:
        view = cv2.resize(image, None, fx=scale, fy=scale)
        for n, p in enumerate(points):
            q = tuple(np.round(np.array(p)*scale).astype(int))
            cv2.circle(view, q, 4, (0, 0, 255), -1)
            cv2.putText(view, str(n), q, cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
        label = ('Click #%d grid (i,j)=%s' % (len(points), indices[len(points)])
                 if len(points) < len(indices) else 'ENTER: solve; right click: undo')
        cv2.putText(view, label, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0), 2)
        cv2.imshow('Select grid intersections', view)
        key = cv2.waitKey(30) & 255
        if key == 27:
            raise RuntimeError('Cancelled')
        if key in (10, 13) and len(points) == len(indices):
            break
    cv2.destroyAllWindows()
    return np.array(points, np.float64)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--image', required=True, help='Image from the ROBOT camera')
    parser.add_argument('--pixels', help='JSON list of [u,v], same order as point_indices; skips GUI')
    parser.add_argument('--output', default='extrinsics.json')
    args = parser.parse_args()
    c = json.loads(Path(args.config).read_text())
    required = ['square_size_m', 'board_origin_body_m', 'board_u_yaw_deg',
                'camera_matrix', 'distortion_coefficients', 'image_size_wh']
    for name in required:
        if c.get(name) is None:
            raise ValueError('Measure/fill config field: ' + name)
    K = np.asarray(c['camera_matrix'], np.float64)
    D = np.asarray(c['distortion_coefficients'], np.float64)
    if K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError('Invalid camera matrix')
    if D.size not in (4, 5, 8, 12, 14) or not np.isfinite(D).all():
        raise ValueError('Use OpenCV pinhole distortion; fisheye coefficients are incompatible')
    image = cv2.imread(args.image)
    if image is None:
        raise ValueError('Cannot read image')
    if list(image.shape[1::-1]) != c['image_size_wh']:
        raise ValueError('Image resolution differs from intrinsic calibration')
    indices = np.asarray(c['point_indices'], np.float64)
    if indices.ndim != 2 or indices.shape[1] != 2 or len(np.unique(indices, axis=0)) != len(indices):
        raise ValueError('Invalid/duplicate grid indices')
    s = float(c['square_size_m'])
    if not np.isfinite(s) or s <= 0:
        raise ValueError('square_size_m must be positive')
    board = np.column_stack([indices*s, np.zeros(len(indices))])
    a = np.deg2rad(float(c['board_u_yaw_deg']))
    T = np.eye(4)
    T[:3, :3] = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    T[:3, 3] = np.asarray(c['board_origin_body_m'], float)
    if not np.isfinite(T).all():
        raise ValueError('Invalid board pose')
    pixels = (np.asarray(json.loads(Path(args.pixels).read_text()), float)
              if args.pixels else pick(image, c['point_indices']))
    # Refine only when explicitly enabled: needs correct clicks near sharp inner corners.
    if c.get('subpixel_refine', False):
        refined = pixels.astype(np.float32).reshape(-1, 1, 2)
        cv2.cornerSubPix(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), refined, (4, 4), (-1, -1),
                        (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
        pixels = refined.reshape(-1, 2).astype(float)
    (rmse, Tbc, projected, errors), candidates = solve(board, pixels, K, D, T, c.get('max_rmse_px', 2.0))
    # Heading/elevation describe optical forward axis, avoiding optical-frame RPY confusion.
    forward = Tbc[:3, 2]
    heading = np.degrees(np.arctan2(forward[1], forward[0]))
    elevation = np.degrees(np.arctan2(forward[2], np.hypot(*forward[:2])))
    ambiguous = any(abs(item[0]-rmse) < .2 and
                    np.linalg.norm(item[1]-Tbc) > .01 for item in candidates[1:])
    result = dict(convention='p_body = T_body_camera @ p_camera; camera x right,y down,z forward; body x forward,y left,z up',
                  length_unit='metre', T_body_camera=Tbc.tolist(),
                  T_camera_body=np.linalg.inv(Tbc).tolist(), camera_position_body_m=Tbc[:3, 3].tolist(),
                  optical_heading_deg=float(heading), optical_elevation_deg=float(elevation),
                  rmse_px=rmse, point_errors_px=errors.tolist(), planar_ambiguity_warning=ambiguous,
                  candidate_rmse_px=[v[0] for v in candidates], configuration=c,
                  image_points_px=pixels.tolist(), source_image=str(Path(args.image).resolve()))
    Path(args.output).write_text(json.dumps(result, indent=2))
    for n, (p, q) in enumerate(zip(pixels, projected)):
        cv2.circle(image, tuple(np.round(p).astype(int)), 4, (0, 0, 255), -1)
        cv2.drawMarker(image, tuple(np.round(q).astype(int)), (0, 255, 0), cv2.MARKER_CROSS, 12, 1)
        cv2.putText(image, str(n), tuple(np.round(p).astype(int)), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 0, 0), 1)
    overlay = str(Path(args.output).with_suffix('.overlay.png'))
    if not cv2.imwrite(overlay, image):
        raise RuntimeError('Could not write overlay')
    print(json.dumps({k: result[k] for k in ['camera_position_body_m', 'optical_heading_deg', 'optical_elevation_deg', 'rmse_px', 'planar_ambiguity_warning']}, indent=2))
    print('Saved:', args.output, overlay)
    if ambiguous:
        print('WARNING: similar planar solutions; repeat with a larger/closer board and check measured camera height.')

if __name__ == '__main__':
    main()
