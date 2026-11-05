"""平面PnP求解核心；单位米，返回相机光学系到车体系。"""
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

