import cv2 as cv
import numpy as np
from apriltag import apriltag

detector = apriltag(
    "tag36h11",
    threads=4,
    maxhamming=0,
    decimate=1.0,
    blur=0.0,
    refine_edges=True
)

CAMERA_Z = 0
CAMERA_ROLL = 0
CAMERA_PITCH = -34.594905 / 180 * np.pi# -np.pi / 2

W = 320
H = 240
K = (
    np.array([[1221.445, 0.0,      637.226],
              [0.0,      1223.398, 502.549],
              [0.0,      0.0,      1.0    ]]) *
    np.array([[W / 1280, 1,        W / 1280],
              [1,        H / 960,  H / 960],
              [1,        1,        1]])
)
DISTANCE_COEFFICIENTS = np.array([ 0.17716814022120847,
                                  -0.4573406421907695,
                                   0.002752733239126054,
                                   0.00036002841308005,
                                   0.17825941966394934],
                                 dtype=np.float64)
ZERO_VECTOR = np.zeros(3, dtype=np.float64)

HIVE_Y = 0.3240623059
HIVE_Z = 1.11632238
TAG_NEAR_Y = 0.06985
TAG_FAR_Y = 0.1651
TAG_BOTTOM_Z = -0.0380534672
TAG_BOTTOM_X = 0.2925840986 + 0.06985 # Bottom + bottom to tag
TAG_SIZE = 0.08255
HALF_TAG_SIZE = TAG_SIZE / 2.0

R = np.array([[ 0, -1 ],
              [ 1,  0 ]])
corner_buffer = 6
transition_size = 5
considered_points = 20


def rotation_2d(angle):
    cos_angle, sin_angle = np.cos(angle), np.sin(angle)
    return np.array([
        [cos_angle, -sin_angle],
        [sin_angle,  cos_angle],
    ], dtype=np.float64)


def rotation_x(angle):
    cos_angle, sin_angle = np.cos(angle), np.sin(angle)
    return np.array([
        [1.0,       0.0,        0.0],
        [0.0, cos_angle, -sin_angle],
        [0.0, sin_angle,  cos_angle],
    ], dtype=np.float64)


def rotation_y(angle):
    cos_angle, sin_angle = np.cos(angle), np.sin(angle)
    return np.array([
        [ cos_angle, 0.0, sin_angle],
        [ 0.0,       1.0, 0.0      ],
        [-sin_angle, 0.0, cos_angle],
    ], dtype=np.float64)


def rotation_z(angle):
    cos_angle, sin_angle = np.cos(angle), np.sin(angle)
    return np.array([
        [cos_angle, -sin_angle, 0.0],
        [sin_angle,  cos_angle, 0.0],
        [0.0,        0.0,       1.0],
    ], dtype=np.float64)


MOUNT_ROTATION = rotation_y(CAMERA_PITCH) @ rotation_x(CAMERA_ROLL)


def tag_positions(red_angle, blue_angle):
    bottom_offset_xz = np.array([TAG_BOTTOM_X - HALF_TAG_SIZE, TAG_BOTTOM_Z], dtype=np.float64)
    top_offset_xz = np.array([TAG_BOTTOM_X + HALF_TAG_SIZE, TAG_BOTTOM_Z], dtype=np.float64)

    red_rotation = rotation_2d(red_angle)
    red_bottom_xz = red_rotation @ bottom_offset_xz
    red_top_xz = red_rotation @ top_offset_xz

    blue_rotation = rotation_2d(blue_angle)
    blue_bottom_xz = blue_rotation @ bottom_offset_xz
    blue_top_xz = blue_rotation @ top_offset_xz

    def audience_corners(bottom_xz, top_xz, center_y):
        return np.array([
            [bottom_xz[0], center_y - HALF_TAG_SIZE, HIVE_Z + bottom_xz[1]],
            [bottom_xz[0], center_y + HALF_TAG_SIZE, HIVE_Z + bottom_xz[1]],
            [top_xz[0],    center_y + HALF_TAG_SIZE, HIVE_Z + top_xz[1]],
            [top_xz[0],    center_y - HALF_TAG_SIZE, HIVE_Z + top_xz[1]],
        ], dtype=np.float64)

    def opposite_corners(bottom_xz, top_xz, center_y):
        return np.array([
            [-bottom_xz[0], center_y + HALF_TAG_SIZE, HIVE_Z - bottom_xz[1]],
            [-bottom_xz[0], center_y - HALF_TAG_SIZE, HIVE_Z - bottom_xz[1]],
            [-top_xz[0],    center_y - HALF_TAG_SIZE, HIVE_Z - top_xz[1]],
            [-top_xz[0],    center_y + HALF_TAG_SIZE, HIVE_Z - top_xz[1]],
        ], dtype=np.float64)

    return {
        34: audience_corners(red_bottom_xz, red_top_xz, -HIVE_Y - TAG_FAR_Y),
        35: audience_corners(red_bottom_xz, red_top_xz, -HIVE_Y - TAG_NEAR_Y),
        36: audience_corners(red_bottom_xz, red_top_xz, -HIVE_Y + TAG_NEAR_Y),
        37: audience_corners(red_bottom_xz, red_top_xz, -HIVE_Y + TAG_FAR_Y),
        33: opposite_corners(red_bottom_xz, red_top_xz, -HIVE_Y - TAG_FAR_Y),
        32: opposite_corners(red_bottom_xz, red_top_xz, -HIVE_Y - TAG_NEAR_Y),
        31: opposite_corners(red_bottom_xz, red_top_xz, -HIVE_Y + TAG_NEAR_Y),
        30: opposite_corners(red_bottom_xz, red_top_xz, -HIVE_Y + TAG_FAR_Y),
        38: audience_corners(blue_bottom_xz, blue_top_xz, HIVE_Y - TAG_FAR_Y),
        39: audience_corners(blue_bottom_xz, blue_top_xz, HIVE_Y - TAG_NEAR_Y),
        40: audience_corners(blue_bottom_xz, blue_top_xz, HIVE_Y + TAG_NEAR_Y),
        41: audience_corners(blue_bottom_xz, blue_top_xz, HIVE_Y + TAG_FAR_Y),
        45: opposite_corners(blue_bottom_xz, blue_top_xz, HIVE_Y - TAG_FAR_Y),
        44: opposite_corners(blue_bottom_xz, blue_top_xz, HIVE_Y - TAG_NEAR_Y),
        43: opposite_corners(blue_bottom_xz, blue_top_xz, HIVE_Y + TAG_NEAR_Y),
        42: opposite_corners(blue_bottom_xz, blue_top_xz, HIVE_Y + TAG_FAR_Y),
    }


def project_points(camera_points):
    # OpenCV camera frame: (+x right, +y down, +z forward) -> (-Y, -Z, X)
    opencv_points = np.column_stack((
        -camera_points[:, 1],
        -camera_points[:, 2],
        camera_points[:, 0],
    )).reshape(-1, 1, 3)

    projected_points, opencv_jacobian = cv.projectPoints(
        opencv_points, ZERO_VECTOR, ZERO_VECTOR, K, DISTANCE_COEFFICIENTS
    )
    camera_jacobian = opencv_jacobian[:, 3:6].reshape(-1, 2, 3)
    jacobians = np.stack(
        (camera_jacobian[:, :, 2], -camera_jacobian[:, :, 0], -camera_jacobian[:, :, 1]),
        axis=-1,
    )
    return projected_points.reshape(-1, 2), jacobians


def runPipeline(image, llrobot):
    heading, red_angle, blue_angle, tag_mode = llrobot[:4]
    tag_mode = int(tag_mode)
    use_red = bool(tag_mode & 0b01)
    use_blue = bool(tag_mode & 0b10)

    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
    detections = [
        detection for detection in detector.detect(gray)
        if (use_red and 30 <= detection["id"] <= 37)
        or (use_blue and 38 <= detection["id"] <= 45)
    ]
    if not detections:
        return np.array([]), image, [0, 0, 0, 0, 0, 0, 0, 0]

    target_means = np.zeros((len(detections), 8), dtype=np.float64)
    target_covariances = np.zeros((len(detections), 8, 8), dtype=np.float64)

    for detection_index, detection in enumerate(detections):
        corners = detection["lb-rb-rt-lt"] - 0.5 # - 0.5 because OpenCV defines (0,0) as the center of the pixel
        tangents = np.roll(corners, -1, axis=0) - corners
        lengths = np.linalg.norm(tangents, axis=1, keepdims=True)
        unit_tangents = tangents / lengths
        previous_unit_tangents = np.roll(unit_tangents, 1, axis=0)
        lengths = lengths[:, 0]

        variances = np.zeros(4)
        for edge_index in range(4):
            start_point = corners[edge_index]
            end_point = corners[(edge_index + 1) % 4]
            cv.line(image, start_point.astype(np.int32), end_point.astype(np.int32), (0, 255, 0), 2)

            outward_normal = R @ unit_tangents[edge_index]

            mapping_start_point = start_point + corner_buffer * unit_tangents[edge_index]
            mapping_length = lengths[edge_index] - 2 * corner_buffer

            if mapping_length < 0:
                variances[edge_index] = lengths[edge_index] ** 2
                continue

            transition = np.linspace(-transition_size / 2, transition_size / 2, transition_size + 1)[None, :, None]
            mapping = (
                mapping_start_point
                + np.linspace(0, mapping_length, considered_points)[:, None, None] * unit_tangents[edge_index]
                + transition * outward_normal
            )
            edge = cv.remap(
                gray,
                mapping[:, :, 0].astype(np.float32),
                mapping[:, :, 1].astype(np.float32),
                cv.INTER_LINEAR,
                borderMode=cv.BORDER_REPLICATE,
            ).astype(np.float64) / 255

            # Central difference so the center is actually the center
            gradient = (edge[:, 2:] - edge[:, :-2]) / 2
            gradient = np.maximum(gradient, 0)
            change = np.sum(gradient, axis=1)
            with np.errstate(divide="ignore", invalid="ignore"):
                center = np.where(
                    change > 0.3,
                    np.sum(transition[0, 1:-1, 0] * gradient, axis=1) / change,
                    lengths[edge_index]
                ) # Sometimes apriltag picks a corner point in bounds but the actual corner is out of bounds, so really penalize this hard
            variances[edge_index] = np.sum(center ** 2) / considered_points

        corner_sines = (
            previous_unit_tangents[:, 0] * unit_tangents[:, 1]
            - previous_unit_tangents[:, 1] * unit_tangents[:, 0]
        )

        corner_jacobian = np.zeros((8, 4))
        corner_indices = np.arange(4)
        valid_corners = corner_sines < -0.1

        with np.errstate(divide="ignore", invalid="ignore"):
            corner_jacobian[2 * corner_indices, (corner_indices - 1) % 4] = np.where(
                valid_corners, unit_tangents[:, 0] / corner_sines, 0
            )
            corner_jacobian[2 * corner_indices + 1, (corner_indices - 1) % 4] = np.where(
                valid_corners, unit_tangents[:, 1] / corner_sines, 0
            )
            corner_jacobian[2 * corner_indices, corner_indices] = np.where(
                valid_corners, -previous_unit_tangents[:, 0] / corner_sines, 0
            )
            corner_jacobian[2 * corner_indices + 1, corner_indices] = np.where(
                valid_corners, -previous_unit_tangents[:, 1] / corner_sines, 0
            )
        covariance = (corner_jacobian * variances) @ corner_jacobian.T

        invalid_corner_indices = np.flatnonzero(~valid_corners)
        covariance[2 * invalid_corner_indices, 2 * invalid_corner_indices] = lengths[invalid_corner_indices] ** 2
        covariance[2 * invalid_corner_indices + 1, 2 * invalid_corner_indices + 1] = lengths[invalid_corner_indices] ** 2

        target_means[detection_index] = corners.reshape(8)
        target_covariances[detection_index] = covariance + 0.02 * np.eye(8) # I assume it can never be better than a variance of 0.02 px^2

    tag_world_positions = tag_positions(red_angle, blue_angle)
    world_points = np.vstack([tag_world_positions[detection["id"]] for detection in detections])

    camera_to_world_rotation = rotation_z(heading) @ MOUNT_ROTATION
    camera_origin_offset = np.array([0.0, 0.0, CAMERA_Z], dtype=np.float64)
    base_camera_points = (world_points - camera_origin_offset) @ camera_to_world_rotation

    # Solve x_normalized * camera_points[0] + camera_points[1] = 0 (and y_normalized) for initial (x, y)
    normalized_points = cv.undistortPoints(
        target_means.reshape(-1, 1, 2), K, DISTANCE_COEFFICIENTS
    ).reshape(-1, 2)
    x_coefficients = (
        normalized_points[:, 0:1] * camera_to_world_rotation[:2, 0]
        + camera_to_world_rotation[:2, 1]
    )
    y_coefficients = (
        normalized_points[:, 1:2] * camera_to_world_rotation[:2, 0]
        + camera_to_world_rotation[:2, 2]
    )
    x_targets = normalized_points[:, 0] * base_camera_points[:, 0] + base_camera_points[:, 1]
    y_targets = normalized_points[:, 1] * base_camera_points[:, 0] + base_camera_points[:, 2]

    corner_variances = np.diagonal(target_covariances, axis1=1, axis2=2).reshape(-1, 2).sum(axis=1)
    corner_weights = 1.0 / np.sqrt(corner_variances)
    equation_weights = np.concatenate((corner_weights, corner_weights))

    # Naive:   Minimizing true reprojection error (x_norm = -c1 / c0) is non-linear and non-convex
    #          because depth c0 contains (x, y) in the denominator, requiring iterative optimization
    #          and a good initial guess to avoid local minima.
    # Solved:  Multiplying through by depth c0 gives x_norm * c0 + c1 = 0. Because camera coordinates
    #          are linear in (x, y), this turns into a purely linear system A @ [x, y] = b that
    #          np.linalg.lstsq solves globally in one shot without an initial guess.
    initial_position, _, _, _ = np.linalg.lstsq(
        np.vstack((x_coefficients, y_coefficients)) * equation_weights[:, None],
        np.concatenate((x_targets, y_targets)) * equation_weights,
        rcond=None,
    )

    camera_points = base_camera_points - initial_position @ camera_to_world_rotation[:2, :]
    if np.any(camera_points[:, 0] <= 0.01):
        return np.array([]), image, [0, 0, 0, 0, 0, 0, 0, 0]

    projected_points, pixel_camera_jacobians = project_points(camera_points)
    position_jacobians = (
        -pixel_camera_jacobians @ camera_to_world_rotation[:2, :].T
    ).reshape(len(detections), 8, 2)
    residuals = projected_points.reshape(len(detections), 8) - target_means

    # Naive:   Computing Sigma^-1 @ J and Sigma^-1 @ r by explicitly inverting Sigma (np.linalg.inv)
    #          is numerically unstable, squares condition number, and amplifies floating-point error
    #          when corners have high directional uncertainty (near-singular covariance).
    # Solved:  np.linalg.solve(Sigma, b) solves the linear system Sigma @ x = b directly via LU/Cholesky
    #          factorization, which is faster and avoids explicit matrix inversion.
    weighted_jacobians = np.linalg.solve(target_covariances, position_jacobians)
    weighted_residuals = np.linalg.solve(target_covariances, residuals[..., None])[..., 0]

    prior_precision = np.eye(2) / 100.0 # x, y prior variance: 100 m^2
    information_matrix = (
        np.sum(position_jacobians.swapaxes(1, 2) @ weighted_jacobians, axis=0)
        + prior_precision
    )
    gradient = (
        np.sum((position_jacobians.swapaxes(1, 2) @ weighted_residuals[..., None])[..., 0], axis=0)
        + prior_precision @ initial_position
    )

    # Naive:   Full non-linear Maximum Likelihood Estimation requires iterative non-linear optimizers
    #          (e.g., Levenberg-Marquardt with damping steps and line searches) to converge.
    # Solved:  Because initial_position from lstsq is already within centimeters of the true pose,
    #          projection is locally linear. A single Gauss-Newton step (H @ delta_p = gradient)
    #          lands directly at the minimum without iterative loops or damping.
    position = initial_position - np.linalg.solve(information_matrix, gradient)
    position_covariance = np.linalg.inv(information_matrix)

    residuals = projected_points.reshape(len(detections), 8) - target_means
    weighted_residuals = np.linalg.solve(target_covariances, residuals[..., None])[..., 0]

    chi2 = np.sum(residuals * weighted_residuals)
    degrees_of_freedom = 4 * len(detections) - 2 # 4 because only 4 line variances
    reduced_chi2 = chi2 / max(1, degrees_of_freedom)

    position_covariance *= max(1, reduced_chi2)

    return np.array([]), image, [
        position[0],
        position[1],
        position_covariance[0, 0],
        position_covariance[0, 1],
        position_covariance[1, 0],
        position_covariance[1, 1],
        reduced_chi2,
        0
    ]