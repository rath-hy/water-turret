from turret_common import frames, topics


def test_topic_names_are_absolute_and_unique():
    names = [v for k, v in vars(topics).items() if k.isupper()]
    assert names, 'no topics defined'
    assert all(n.startswith('/') for n in names)
    assert len(names) == len(set(names))


def test_frame_names_are_unique():
    names = [v for k, v in vars(frames).items() if k.isupper() and not k.endswith('_JOINT')]
    assert len(names) == len(set(names))
