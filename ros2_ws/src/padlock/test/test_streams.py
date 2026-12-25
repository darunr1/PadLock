from types import SimpleNamespace

from padlock.streams import StreamCheck, valid_image, valid_position


def test_all_streams_must_advance_and_remain_fresh():
    check = StreamCheck()
    for key in check.count:
        for i in range(1, 4):
            check.observe(key, i, True, i / 10)
    assert check.missing(0.4) == []
    check.observe("image", 3, True, 0.5)
    check.observe("position", 4, False, 0.5)
    assert set(check.missing(0.5)) == {"image", "position"}
    assert len(check.missing(2)) == 4


def test_reject_truncated_image_and_invalid_estimate():
    image = SimpleNamespace(width=4, height=2, step=12, encoding="rgb8", data=bytes(24))
    assert valid_image(image)
    image.data = bytes(22)
    assert not valid_image(image)
    position = SimpleNamespace(xy_valid=True, z_valid=True, x=0, y=0, z=-1)
    assert valid_position(position)
    position.z = float("nan")
    assert not valid_position(position)
