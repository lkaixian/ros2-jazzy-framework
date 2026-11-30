import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from bake_world import vocabulary  # noqa: E402


def test_the_extra_prompts_come_after_the_stock_classes_once_each():
    assert vocabulary(['person', 'laptop'], ' black paper bag, ,laptop,shopping bag') == \
        ['person', 'laptop', 'black paper bag', 'shopping bag']
