import numpy as np


def homogeneous(matrix):
    matrix = np.asarray(matrix, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.array_equal(matrix[3], [0, 0, 0, 1])):
        raise ValueError('Expected a finite homogeneous 4x4 matrix.')
    if np.linalg.cond(matrix[:3, :3]) > 1e6:
        raise ValueError('Singular or ill-conditioned linear transform.')
    return matrix


def calibration_matrix(matrix):
    """Check a metric QR24 map without projecting its linear part onto SO(3)."""
    matrix = homogeneous(matrix)
    linear = matrix[:3, :3]
    scales = np.linalg.svd(linear, compute_uv=False)
    # Broad sanity limits for meter-to-meter maps, not measured accuracy limits.
    if np.linalg.det(linear) <= 0 or scales.min() < 0.5 or scales.max() > 2.0:
        raise ValueError(f'Implausible QR24 handedness or scale (singular values {scales}).')
    return matrix


def transform_from_ros(transform):
    rotation = transform.rotation
    quaternion = np.array([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError('Invalid TF quaternion.')
    x, y, z, w = quaternion / norm
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    matrix = np.eye(4)
    matrix[:3, :3] += 2 * (w * cross + cross @ cross)
    translation = transform.translation
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return homogeneous(matrix)


def solve_qr24(pairs):
    """Solve A X = Y B with the fixed homogeneous bottom rows."""
    # Ernst et al., QR24, doi:10.1002/rcs.1427.
    if len(pairs) < 3:
        raise ValueError('At least three distinct pose pairs are required.')

    blocks, targets = [], []
    for a, b in pairs:
        a, b = homogeneous(a), homogeneous(b)
        # Column-wise vectorization of A_R X_top - Y_top B = [0 | -a_t].
        rhs = np.zeros((3, 4))
        rhs[:, 3] = -a[:3, 3]
        x_block = np.kron(np.eye(4), a[:3, :3])
        y_block = -np.kron(b.T, np.eye(3))
        blocks.append(np.hstack((x_block, y_block)))
        targets.append(rhs.ravel(order='F'))

    design = np.vstack(blocks)
    q, r = np.linalg.qr(design, mode='reduced')
    rank = np.linalg.matrix_rank(r, tol=np.linalg.norm(r, 2) * 1e-8)
    condition = float(np.linalg.cond(r))
    if rank != 24 or condition > 1e5:
        raise ValueError(f'Insufficient pose diversity: rank {rank}/24, condition {condition:.3g}.')

    coefficients = np.linalg.solve(r, q.T @ np.concatenate(targets))
    x, y = np.eye(4), np.eye(4)
    x[:3] = coefficients[:12].reshape((3, 4), order='F')
    y[:3] = coefficients[12:].reshape((3, 4), order='F')
    homogeneous(x)
    homogeneous(y)

    errors = np.array([(a @ x - y @ b)[:3] for a, b in pairs])
    return x, y, {
        'pairs': len(pairs),
        'rank': int(rank),
        'condition': condition,
        'translation_rms_m': float(np.sqrt(np.mean(np.sum(errors[:, :, 3] ** 2, axis=1)))),
        'linear_rms': float(np.sqrt(np.mean(np.sum(errors[:, :, :3] ** 2, axis=(1, 2))))),
    }
