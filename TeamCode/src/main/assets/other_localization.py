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
CAMERA_PITCH = -np.pi / 2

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
MARGIN = 0.15
ZERO_VECTOR = np.zeros(3, dtype=np.float64)
EYE_5 = np.eye(5, dtype=np.float64)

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

OPTIMIZATION_ITERATIONS = 15
DAMPING_STEPS = 12
INITIAL_DAMPING = 1.0
MINIMUM_DAMPING = 1e-6
STEP_TOLERANCE = 1e-6
GRADIENT_TOLERANCE = 1e-6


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


def rotation_z_derivative(angle):
    cos_angle, sin_angle = np.cos(angle), np.sin(angle)
    return np.array([
        [-sin_angle, -cos_angle, 0.0],
        [ cos_angle, -sin_angle, 0.0],
        [ 0.0,        0.0,       0.0],
    ], dtype=np.float64)


MOUNT_ROTATION = rotation_y(CAMERA_PITCH) @ rotation_x(CAMERA_ROLL)

POSITION_SEEDS = [
    np.array([  0,   0,          0    ]),
    np.array([ 72,  72,  5 * np.pi / 4]) * np.array([0.0254, 0.0254, 1]),
    np.array([ 72, -72,  3 * np.pi / 4]) * np.array([0.0254, 0.0254, 1]),
    np.array([-72,  72,     -np.pi / 4]) * np.array([0.0254, 0.0254, 1]),
    np.array([-72, -72,      np.pi / 4]) * np.array([0.0254, 0.0254, 1]),
    np.array([ 72,   0,     -np.pi    ]) * np.array([0.0254, 0.0254, 1]),
    np.array([  0,  72,     -np.pi / 2]) * np.array([0.0254, 0.0254, 1]),
    np.array([-72,   0,          0    ]) * np.array([0.0254, 0.0254, 1]),
    np.array([  0, -72,      np.pi / 2]) * np.array([0.0254, 0.0254, 1]),
]
TILT_SEEDS = [
    np.array([ np.pi / 6,  np.pi / 6]),
    np.array([ np.pi / 6, -np.pi / 6]),
    np.array([-np.pi / 6,  np.pi / 6]),
    np.array([-np.pi / 6, -np.pi / 6]),
]
STATE_SEEDS = [
    np.concatenate((position_seed, tilt_seed))
    for position_seed in POSITION_SEEDS
    for tilt_seed in TILT_SEEDS
]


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
    x_camera = -camera_points[:, 1]
    y_camera = -camera_points[:, 2]
    z_camera = camera_points[:, 0]

    with np.errstate(divide="ignore", invalid="ignore"):
        u_pinhole = K[0, 0] * (x_camera / z_camera) + K[0, 2]
        v_pinhole = K[1, 1] * (y_camera / z_camera) + K[1, 2]

        projected_points = np.column_stack((u_pinhole, v_pinhole))
        jacobians = np.zeros((len(camera_points), 2, 3), dtype=np.float64)
        jacobians[:, 0, 0] = -K[0, 0] * (x_camera / (z_camera ** 2))
        jacobians[:, 0, 1] = -K[0, 0] / z_camera
        jacobians[:, 1, 0] = -K[1, 1] * (y_camera / (z_camera ** 2))
        jacobians[:, 1, 2] = -K[1, 1] / z_camera

    # Prevent extreme off-axis points from folding back on-screen under distortion
    is_near_frame = (
        (-MARGIN * W <= u_pinhole) & (u_pinhole <= (1 + MARGIN) * W) &
        (-MARGIN * H <= v_pinhole) & (v_pinhole <= (1 + MARGIN) * H)
    )

    if np.any(is_near_frame):
        opencv_points = np.column_stack((
            x_camera[is_near_frame],
            y_camera[is_near_frame],
            z_camera[is_near_frame],
        )).reshape(-1, 1, 3)

        distorted_points, opencv_jacobian = cv.projectPoints(
            opencv_points, ZERO_VECTOR, ZERO_VECTOR, K, DISTANCE_COEFFICIENTS
        )
        projected_points[is_near_frame] = distorted_points.reshape(-1, 2)

        camera_jacobian = opencv_jacobian[:, 3:6].reshape(-1, 2, 3)
        jacobians[is_near_frame] = np.stack(
            (camera_jacobian[:, :, 2], -camera_jacobian[:, :, 0], -camera_jacobian[:, :, 1]),
            axis=-1,
        )

    return projected_points, jacobians


def project_state(state, tag_ids):
    x, y, heading, red_angle, blue_angle = state
    tag_world_positions = tag_positions(red_angle, blue_angle)
    world_points = np.vstack([tag_world_positions[tag_id] for tag_id in tag_ids])

    yaw_rotation = rotation_z(heading)
    yaw_rotation_derivative = rotation_z_derivative(heading)
    camera_to_world_rotation = yaw_rotation @ MOUNT_ROTATION
    camera_origin = np.array([x, y, CAMERA_Z], dtype=np.float64)

    world_offsets = world_points - camera_origin
    camera_points = world_offsets @ camera_to_world_rotation
    if np.any(camera_points[:, 0] <= 0.01):
        return None, None

    projected_points, pixel_camera_jacobians = project_points(camera_points)

    # Columns of state vector: [x, y, heading, red_angle, blue_angle]
    camera_state_jacobians = np.zeros((len(world_points), 3, 5), dtype=np.float64)
    camera_state_jacobians[:, :, 0] = -camera_to_world_rotation[0, :]
    camera_state_jacobians[:, :, 1] = -camera_to_world_rotation[1, :]
    camera_state_jacobians[:, :, 2] = world_offsets @ (yaw_rotation_derivative @ MOUNT_ROTATION)

    world_tilt_derivatives = np.column_stack((
        -(world_points[:, 2] - HIVE_Z),
        np.zeros(len(world_points), dtype=np.float64),
        world_points[:, 0],
    ))
    camera_tilt_derivatives = world_tilt_derivatives @ camera_to_world_rotation

    is_red_corner = np.repeat((30 <= tag_ids) & (tag_ids <= 37), 4)
    camera_state_jacobians[is_red_corner, :, 3] = camera_tilt_derivatives[is_red_corner]
    camera_state_jacobians[~is_red_corner, :, 4] = camera_tilt_derivatives[~is_red_corner]

    state_jacobians = pixel_camera_jacobians @ camera_state_jacobians
    return (
        projected_points.reshape(len(tag_ids), 8),
        state_jacobians.reshape(len(tag_ids), 8, 5),
    )


def runPipeline(image, llrobot):
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
    detections = [
        detection for detection in detector.detect(gray)
        if 30 <= detection["id"] <= 45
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

    tag_ids = np.array([detection["id"] for detection in detections])

    best_cost = np.inf
    best_state = None

    for seed in STATE_SEEDS:
        state = seed.copy()
        projected_points, state_jacobians = project_state(state, tag_ids)
        if projected_points is None:
            continue

        residuals = projected_points - target_means

        # Naive:   Computing Sigma^-1 @ J and Sigma^-1 @ r by explicitly inverting Sigma (np.linalg.inv)
        #          is numerically unstable, squares condition number, and amplifies floating-point error
        #          when corners have high directional uncertainty (near-singular covariance).
        # Solved:  np.linalg.solve(Sigma, b) solves the linear system Sigma @ x = b directly via LU/Cholesky
        #          factorization, which is faster and avoids explicit matrix inversion.
        weighted_residuals = np.linalg.solve(target_covariances, residuals[..., None])[..., 0]
        current_cost = 0.5 * np.sum(residuals * weighted_residuals)
        damping = INITIAL_DAMPING

        for iteration in range(OPTIMIZATION_ITERATIONS):
            state_gradient = np.sum(
                (state_jacobians.swapaxes(1, 2) @ weighted_residuals[..., None])[..., 0],
                axis=0,
            )
            if np.linalg.norm(state_gradient) < GRADIENT_TOLERANCE:
                break

            weighted_jacobians = np.linalg.solve(target_covariances, state_jacobians)
            hessian = np.sum(state_jacobians.swapaxes(1, 2) @ weighted_jacobians, axis=0)

            accepted = False
            for damping_step in range(DAMPING_STEPS):
                state_step = np.linalg.solve(hessian + damping * EYE_5, state_gradient)
                candidate_state = state - state_step
                candidate_points, candidate_jacobians = project_state(candidate_state, tag_ids)
                if candidate_points is not None:
                    candidate_residuals = candidate_points - target_means
                    candidate_weighted_residuals = np.linalg.solve(
                        target_covariances, candidate_residuals[..., None]
                    )[..., 0]
                    candidate_cost = 0.5 * np.sum(candidate_residuals * candidate_weighted_residuals)
                    if candidate_cost < current_cost:
                        state = candidate_state
                        projected_points = candidate_points
                        state_jacobians = candidate_jacobians
                        residuals = candidate_residuals
                        weighted_residuals = candidate_weighted_residuals
                        current_cost = candidate_cost
                        damping = max(MINIMUM_DAMPING, damping * 0.3)
                        accepted = True
                        break
                damping *= 10.0

            if not accepted or np.linalg.norm(state_step) < STEP_TOLERANCE:
                break

        if current_cost < best_cost:
            best_cost = current_cost
            best_state = state

    if best_state is None:
        return np.array([]), image, [0, 0, 0, 0, 0, 0, 0, 0]

    best_projected_points, best_jacobians = project_state(best_state, tag_ids)

    # Fisher information matrix: sum_k (J_k^T @ Sigma_k^{-1} @ J_k), shape (5, 5)
    weighted_jacobians = np.linalg.solve(target_covariances, best_jacobians)
    information_matrix = np.sum(best_jacobians.swapaxes(1, 2) @ weighted_jacobians, axis=0)
    prior_precision = np.diag([
        1.0 / 100.0,          # x prior variance: 100 m^2
        1.0 / 100.0,          # y prior variance: 100 m^2
        1.0 / (np.pi ** 2),   # heading prior variance: pi^2 rad^2
        1.0 / (np.pi ** 2),   # red_angle prior variance: pi^2 rad^2
        1.0 / (np.pi ** 2),   # blue_angle prior variance: pi^2 rad^2
    ])
    state_covariance = np.linalg.inv(information_matrix + prior_precision)

    residuals = best_projected_points - target_means
    weighted_residuals = np.linalg.solve(target_covariances, residuals[..., None])[..., 0]
    chi2 = np.sum(residuals * weighted_residuals)
    degrees_of_freedom = 4 * len(detections) - 5 # 4 because only 4 line variances
    reduced_chi2 = chi2 / max(1, degrees_of_freedom)

    state_covariance *= max(1.0, reduced_chi2)

    return np.array([]), image, [
        best_state[0],
        best_state[1],
        state_covariance[0, 0],
        state_covariance[0, 1],
        state_covariance[1, 0],
        state_covariance[1, 1],
        reduced_chi2,
    ]