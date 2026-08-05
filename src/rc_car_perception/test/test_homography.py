import numpy as np

from rc_car_perception.homography import calculate_homography, pixel_to_map


def test_calculate_homography_maps_known_points():
    image_points = np.array(
        [[100, 100], [500, 80], [550, 400], [70, 420], [300, 250]],
        dtype=np.float64,
    )
    expected_h = np.array(
        [[0.01, 0.001, -1.0], [0.0005, -0.012, 4.0], [0.0001, 0.0002, 1.0]],
        dtype=np.float64,
    )
    homogeneous = np.column_stack((image_points, np.ones(len(image_points))))
    mapped_homogeneous = homogeneous @ expected_h.T
    map_points = mapped_homogeneous[:, :2] / mapped_homogeneous[:, 2:]

    actual_h, inliers, errors = calculate_homography(
        image_points, map_points, ransac_threshold_m=0.001
    )

    assert inliers.all()
    assert errors.max() < 1.0e-6
    for pixel, expected in zip(image_points, map_points):
        actual = pixel_to_map(pixel[0], pixel[1], actual_h)
        assert np.allclose(actual, expected, atol=1.0e-6)


def test_calculate_homography_rejects_fewer_than_four_points():
    points = np.array([[0, 0], [1, 0], [0, 1]], dtype=np.float64)
    try:
        calculate_homography(points, points)
    except ValueError as error:
        assert "At least four" in str(error)
    else:
        raise AssertionError("Expected ValueError")
