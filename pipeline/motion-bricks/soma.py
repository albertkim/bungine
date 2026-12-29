"""Offline MotionBricks SOMA v6. World matrices are relative to the SOMA T bind."""

import hashlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SOMA_NAMES = (
    'pelvis spine1 spine2 chest neck neck2 head jaw eyeL eyeR '
    'clavicleL upperArmL forearmL handL thumbL middleL '
    'clavicleR upperArmR forearmR handR thumbR middleR '
    'thighL shinL footL toeL thighR shinR footR toeR'
).split()
SOMA_PARENTS = [
    -1, 0, 1, 2, 3, 4, 5, 6, 6, 6,
    3, 10, 11, 12, 13, 13, 3, 16, 17, 18, 19, 19,
    0, 22, 23, 24, 0, 26, 27, 28,
]
SOMA_HASHES = {
    'soma.onnx': '6c9f78e23decbda8e1cfd1b0cc96980ea4b24b3ca2c808d03b058f48f82fc9ef',
    'joints.npy': '57add41fb635ad9b43e85478954c05087b07d57184676ebb5cfe3c5864b5daac',
}
FPS = 30


def fk(root, q, rest):
    p = np.empty((len(root), len(SOMA_NAMES), 3))
    p[:, 0] = root
    for j, parent in enumerate(SOMA_PARENTS[1:], 1):
        p[:, j] = p[:, parent] + q[:, parent] @ (rest[j] - rest[parent])
    return p


def heading(p):
    """Unwrapped facing in radians, from +Z towards +X."""
    left = p[:, 22] - p[:, 26]
    return np.unwrap(np.arctan2(-left[:, 2], left[:, 0]))


def goal(x=0.0, z=0.0, yaw=0.0, speed=1.42, yaw_rate=0.0, y=0.975, frames=4, travel_yaw=None):
    """Constant speed and turn rate. Travel defaults to the body's facing."""
    if travel_yaw is None:
        travel_yaw = yaw
    t = np.arange(frames) / FPS
    # Integrate the circular arc, including its straight-line limit.
    half = yaw_rate * t / 2
    distance = speed * t * np.sinc(half / np.pi)
    root = np.column_stack((x + distance * np.sin(travel_yaw + half), np.full_like(t, y),
                            z + distance * np.cos(travel_yaw + half)))
    facing = Rotation.from_euler('y', (yaw + yaw_rate * t)[:, None]).as_matrix()
    return root, np.repeat(facing[:, None], len(SOMA_NAMES), axis=1)


def _directml_graph(model):
    """Collapse batch and time for DirectML's four-dimensional MatMul."""
    import onnx

    graph = model.graph
    for value in graph.input:
        value.type.tensor_type.shape.dim[0].dim_value = 1
    nodes = []
    for node in graph.node:
        if node.name not in ('/MatMul', '/MatMul_1', '/MatMul_2', '/MatMul_3'):
            nodes.append(node)
            continue
        out = node.output[0]
        nodes.append(onnx.helper.make_node('Shape', [node.input[0]], [out + 'shape']))
        for i, count in enumerate((-1, 1)):
            label = out + str(i)
            shape = np.array([count, 30, 3, 3], dtype=np.int64)
            graph.initializer.append(onnx.numpy_helper.from_array(shape, label + 'shape'))
            nodes.append(onnx.helper.make_node('Reshape', [node.input[i], label + 'shape'], [label]))
        nodes.append(onnx.helper.make_node('MatMul', [out + '0', out + '1'], [out + 'product']))
        nodes.append(onnx.helper.make_node('Reshape', [out + 'product', out + 'shape'], [out]))
    del graph.node[:]
    graph.node.extend(nodes)
    return model.SerializeToString()


def _unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


class SomaSession:
    def __init__(self, assets_dir, provider=None):
        import onnx
        import onnxruntime as ort

        assets = Path(assets_dir)
        for name, digest in SOMA_HASHES.items():
            with (assets / name).open('rb') as file:
                if hashlib.file_digest(file, 'sha256').hexdigest() != digest:
                    raise ValueError(f'Expected SOMA v6 {name}')
        available = ort.get_available_providers()
        if provider is None:
            priority = ('CUDAExecutionProvider', 'DmlExecutionProvider', 'CPUExecutionProvider')
            provider = next((p for p in priority if p in available), None)
        if provider not in available:
            raise ValueError(f'Unavailable ONNX provider {provider}, available {available}')

        self.rest = np.load(assets / 'joints.npy')
        path = str(assets / 'soma.onnx')
        model = onnx.load(path)
        bind = next(node for node in model.graph.node if node.name == '/Constant_74')
        self.bind = onnx.numpy_helper.to_array(bind.attribute[0].t).squeeze().copy()
        options = ort.SessionOptions()
        if provider == 'DmlExecutionProvider':
            path = _directml_graph(model)
            options.enable_mem_pattern = False
            options.intra_op_num_threads = 1
            options.log_severity_level = 3
        del model
        self.session = ort.InferenceSession(path, options, providers=[provider])
        if self.session.get_providers()[0] != provider:
            raise RuntimeError(f'ONNX Runtime did not activate {provider}')
        self.provider = provider

    def predict(self, before, target, count=4, body=True, min_tokens=6, max_tokens=16, floor_y=0.0):
        """Return root XYZ, world matrices, heel/toe confidences and world velocities."""
        if not isinstance(count, (int, np.integer)) or not 1 <= count <= 4:
            raise ValueError('Expected 1 to 4 target poses')
        if not all(isinstance(n, (int, np.integer)) for n in (min_tokens, max_tokens)) or not (
            6 <= min_tokens <= max_tokens <= 16
        ):
            raise ValueError('Expected 6 <= min_tokens <= max_tokens <= 16')
        if min(map(len, before[:2])) < 4 or min(map(len, target[:2])) < count:
            raise ValueError('Need four context poses and at least count target poses')
        slots = np.arange(8)
        indices = np.minimum(slots[:4], count - 1)
        root, q = (np.concatenate((a[-4:], b[indices])) for a, b in zip(before[:2], target[:2]))
        # One local datum per prediction preserves the grade across the eight input slots.
        root[:, 1] -= floor_y
        p = fk(root, q, self.rest)
        align = Rotation.from_euler('y', np.pi / 2 - heading(p)[3]).as_matrix()
        origin = root[3] * [1, 0, 1]
        p = (p - origin) @ align.T
        yaw = heading(p)
        world = np.c_[p[:, 0], np.cos(yaw), np.sin(yaw)]
        local = np.c_[yaw, world[:, 0], world[:, 2]]
        velocity = np.diff(local, axis=0, append=local[-1:]) * FPS
        velocity[[3, count + 3]] = 0
        # The network stores the first two columns in each joint's own bind axes.
        axes = (align @ q @ self.bind.swapaxes(-1, -2)).swapaxes(-1, -2)
        pose = np.c_[(p[:, 1:] - p[:, :1] * [1, 0, 1]).reshape(8, -1), axes[:, :, :2].reshape(8, -1)]
        valid = slots < 4 + count
        inputs = {}
        for key, data, mask in (
            ('global_root_values', world, valid),
            ('local_root_values', np.c_[velocity, world[:, 1]], valid & (slots != 3) & (slots != count + 3)),
            ('local_poses', pose, valid & ((slots < 4) | body)),
        ):
            inputs[key] = data[None].astype(np.float32)
            inputs['has_' + key] = mask[None].astype(np.int32)
        counts = np.arange(6, 17)
        inputs['allowed_pred_num_tokens'] = ((min_tokens <= counts) & (counts <= max_tokens))[None].astype(np.int32)
        output, tokens = self.session.run(['pred_global_motions', 'pred_num_tokens'], inputs)
        y = output[0, 3 : 4 * tokens.item() - 3]
        if not min_tokens <= tokens.item() <= max_tokens or not np.isfinite(y).all():
            raise ValueError('Invalid SOMA prediction')
        positions = y[:, :3] @ align + origin
        positions[:, 1] += floor_y
        axes = y[:, 92:272].reshape(-1, 30, 2, 3) @ align
        x = _unit(axes[:, :, 0])
        z = _unit(np.cross(x, axes[:, :, 1]))
        matrices = np.stack([x, np.cross(z, x), z], axis=-1) @ self.bind
        velocities = y[:, 272:362].reshape(-1, 30, 3) @ align
        return positions, matrices, y[:, 362:366].clip(0, 1), velocities
