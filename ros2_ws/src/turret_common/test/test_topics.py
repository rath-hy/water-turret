from turret_common import topics


def test_topic_names_are_absolute_and_unique():
    names = [v for k, v in vars(topics).items() if k.isupper()]
    assert names, 'no topics defined'
    assert all(n.startswith('/turret/') for n in names)
    assert len(names) == len(set(names))
