"""Tests for additional types passed to a component launched in its own process.

The launcher passes the supported types added by derived packages to every
process by name (``--additional_types``). The types must then be usable in the
topics the process parses.

A derived package can also add its own converter to a type. A component then
uses the converter of its own package.
"""

import json

import pytest
from std_msgs.msg import String as ROSString

from ros_sugar.core.component import BaseComponent
from ros_sugar.io import supported_types
from ros_sugar.io.topic import Topic


class UnregisteredStatus(supported_types.SupportedType):
    """A type defined in a module that does not register it, as a derived
    package that registers its types in another module"""

    _ros_type = ROSString


@pytest.fixture
def registry(monkeypatch):
    """A registry without the type, restored after the test"""
    types = dict(supported_types._additional_types)
    monkeypatch.setattr(supported_types, "_additional_types", types)
    return types


def test_passed_types_can_be_used_in_topics(registry):
    """Regression: the types were only kept on the component, which topics do
    not read, so topics of these types were rejected in the new process"""
    component = BaseComponent(component_name="additional_types_test")
    serialized = f"{UnregisteredStatus.__module__}.{UnregisteredStatus.__qualname__}"

    component.set_additional_types(json.dumps([serialized]))

    topic = Topic(name="status", msg_type="UnregisteredStatus")
    assert topic.msg_type is UnregisteredStatus
    assert UnregisteredStatus in component._additional_types


def test_component_picks_the_converter_of_its_package(monkeypatch):
    """Regression: the whole module of the component was compared with the
    package of each converter, so the first converter was always picked"""

    def convert(output, **_):
        return ROSString(data=output)

    convert.__module__ = "derived_package.types"
    own = supported_types.String.convert
    monkeypatch.setattr(supported_types.String, "convert", [convert, own])

    component = BaseComponent(
        component_name="converter_pick_test",
        outputs=[Topic(name="text", msg_type=supported_types.String)],
    )

    assert component.out_topics[0].msg_type.convert == own


def test_component_of_a_recipe_file_picks_the_first_callback(monkeypatch):
    """Regression: a component class of a module without a dot in its name, as
    one written in a recipe file, raised an error on an input with two callbacks"""

    class RecipeComponent(BaseComponent):
        __module__ = "__main__"

    class DerivedCallback(supported_types.String.callback):
        __module__ = "derived_package.callbacks"

    first = supported_types.String.callback
    monkeypatch.setattr(supported_types.String, "callback", [first, DerivedCallback])

    component = RecipeComponent(
        component_name="callback_pick_test",
        inputs=[Topic(name="text", msg_type=supported_types.String)],
    )

    assert component.in_topics[0].msg_type.callback is first
