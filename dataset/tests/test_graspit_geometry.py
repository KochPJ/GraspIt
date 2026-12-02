import numpy as np

from scripts.graspit_geometry import (
    camera_transforms,
    fingertips_to_palm,
    invert_transform,
    object_points_to_world,
    palm_to_fingertips,
    palm_visible_in_depth,
    quaternion_wxyz_to_rotation,
    transform_points,
)


def test_fingertip_palm_roundtrip():
    fingertips = np.eye(4)
    fingertips[:3, 3] = [0.2, 0.3, 0.4]

    palm = fingertips_to_palm(fingertips, 0.05)

    np.testing.assert_allclose(palm[:3, 3], [0.2, 0.3, 0.35])
    np.testing.assert_allclose(
        palm_to_fingertips(palm, 0.05),
        fingertips,
    )


def test_usd_camera_flip_and_inverse():
    camera = {
        "cameraViewTransform": np.eye(4).reshape(
            -1, order="F"
        ).tolist()
    }

    t_camera_world, t_world_camera = camera_transforms(camera)

    np.testing.assert_allclose(
        t_camera_world,
        np.diag([1.0, -1.0, -1.0, 1.0]),
    )
    np.testing.assert_allclose(
        t_world_camera @ t_camera_world,
        np.eye(4),
    )


def test_world_camera_roundtrip():
    transform = np.eye(4)
    transform[:3, 3] = [0.1, -0.2, 0.3]

    point = np.array([[1.0, 2.0, 3.0]])

    camera_point = transform_points(transform, point)
    recovered = transform_points(invert_transform(transform), camera_point)

    np.testing.assert_allclose(recovered, point)


def test_obj_scale_then_pose_without_extra_flip():
    transform = np.eye(4)
    transform[:3, 3] = [1.0, 2.0, 3.0]

    result = object_points_to_world(
        np.array([[1.0, 2.0, 3.0]]),
        transform,
        np.array([2.0, 3.0, 4.0]),
    )

    np.testing.assert_allclose(result, [[3.0, 8.0, 15.0]])


def test_zero_quaternion_matches_old_loader():
    np.testing.assert_allclose(
        quaternion_wxyz_to_rotation([0, 0, 0, 0]),
        np.eye(3),
    )


def test_depth_visibility():
    depth = np.ones((10, 10), dtype=np.float64)
    intrinsics = np.array([5.0, 5.0, 1.0, 1.0])

    assert palm_visible_in_depth(
        np.array([0.0, 0.0, 1.005]),
        intrinsics,
        depth,
        margin_m=0.01,
    )

    assert not palm_visible_in_depth(
        np.array([0.0, 0.0, 1.02]),
        intrinsics,
        depth,
        margin_m=0.01,
    )