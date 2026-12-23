# SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
# SPDX-License-Identifier: BSD-3-Clause

# Ignore access to protected/private members. We use access to protected
# members of other classes to implement accessor objects.
# pyright: reportPrivateUsage = false
# Ignore missing source for xronos._runtime
# pyright: reportMissingModuleSource = false

import datetime
import enum
import inspect
import weakref
from collections.abc import Callable
from typing import (
    Any,
    Generic,
    ParamSpec,
    Self,
    TypeAlias,
    TypeVar,
    cast,
    get_origin,
    overload,
)

import xronos._cpp_sdk as sdk

T = TypeVar("T")
R = TypeVar("R", bound="Reactor")
R_co = TypeVar("R_co", bound="Reactor", covariant=True)
P = ParamSpec("P")

SdkElem = TypeVar("SdkElem", bound=sdk.Element)
Elem = TypeVar("Elem", bound="Element")


AttributeValue: TypeAlias = str | bool | int | float
AttributeMap: TypeAlias = dict[str, AttributeValue]


class InvalidReactionHandler(TypeError):
    """Exception raised when a reaction declaration returns an invalid handler."""


def get_source_location() -> sdk.SourceLocation:
    stack = inspect.stack()
    # The frame that we are looking for is 2 frames up the stack. 1 up gets to
    # the caller of this function and 2 up gets to their caller.
    frame = stack[2]
    # In case of generics there might be another level of indirection and we
    # have to go one more frame up.
    if frame.filename.endswith("typing.py"):
        frame = stack[3]

    pos = frame.positions
    lineno = pos.lineno if pos and pos.lineno else frame.lineno
    end_lineno = pos.end_lineno if pos and pos.end_lineno else lineno
    col_offset = pos.col_offset if pos and pos.col_offset else 0
    end_col_offset = pos.end_col_offset if pos and pos.end_col_offset else 80
    return sdk.SourceLocation(
        function=frame.function,
        file_=frame.filename,
        start_line=lineno,
        end_line=end_lineno,
        start_column=col_offset,
        end_column=end_col_offset,
    )


def _weak_method(method: Callable[[], None], error: str) -> Callable[[], None]:
    """Return a function that calls the bound ``method`` and holds its object weakly.

    Python's garbage collector cannot traverse references held by native code.
    A function held by a native object must therefore not hold the Python
    object that owns the native object. Such a reference would form a cycle
    that the garbage collector never frees.

    The caller must keep the method's object alive for as long as native code
    may call the function. If the object has been freed, the function raises a
    ``RuntimeError`` with the message ``error``.
    """
    ref = weakref.WeakMethod(method)

    def call() -> None:
        bound = ref()
        if bound is None:
            raise RuntimeError(error)
        bound()

    return call


def _article(name: str) -> str:
    """Return the indefinite article for a type name."""
    return "an" if name[0].lower() in "aeiou" else "a"


def _type_names(expected: type | tuple[type, ...]) -> str:
    """Format the names of the expected types as an enumeration."""
    types = expected if isinstance(expected, tuple) else (expected,)
    names = [cls.__name__ for cls in types]
    if len(names) <= 2:  # noqa: PLR2004
        return " or ".join(names)
    return ", ".join(names[:-1]) + ", or " + names[-1]


def _type_error(
    subject: str, expected: type | tuple[type, ...], value: object
) -> TypeError:
    """Create a `TypeError` reporting the expected and the received type."""
    expected_names = _type_names(expected)
    received = type(value).__name__
    return TypeError(
        f"{subject} must be {_article(expected_names)} {expected_names}, "
        f"but got {_article(received)} {received}."
    )


def _check_type(
    value: object,
    expected: type | tuple[type, ...],
    *,
    param: str,
    func: str,
) -> None:
    """Raise a `TypeError` if the value is not an instance of an expected type."""
    if not isinstance(value, expected):
        raise _type_error(f"The argument '{param}' to {func}()", expected, value)


def _check_assigned_type(
    value: object, expected: type | tuple[type, ...], *, prop: str
) -> None:
    """Raise a `TypeError` if the assigned value is not of an expected type."""
    if not isinstance(value, expected):
        raise _type_error(f"The value assigned to {prop}", expected, value)


def _check_attributes(attributes: "dict[Any, Any] | None", *, func: str) -> None:
    """Raise a `TypeError` if the attribute map or any of its entries is mistyped."""
    if attributes is None:
        return
    _check_type(attributes, dict, param="attributes", func=func)
    for key, value in attributes.items():
        if not isinstance(key, str):
            raise _type_error(
                f"Each key of the argument 'attributes' to {func}()", str, key
            )
        if not isinstance(value, str | bool | int | float):
            raise _type_error(
                f"Each value of the argument 'attributes' to {func}()",
                (str, bool, int, float),
                value,
            )


class Element:
    """A named part of an application that the runtime tracks.

    An element is a port, a timer, a physical event, startup, shutdown, a
    reaction, a metric, or a reactor. Its container is a reactor or the
    environment.

    Elements should not be instantiated directly. Use the corresponding
    ``<Element>Declaration`` classes instead.
    """

    def __init__(self, sdk_instance: sdk.Element) -> None:
        self.__sdk_instance = sdk_instance

    def _get_sdk_instance(self, cls: type[SdkElem]) -> SdkElem:
        assert isinstance(self.__sdk_instance, cls)
        return self.__sdk_instance

    @property
    def name(self) -> str:
        """Name of the element (read-only)."""
        return self.__sdk_instance.name

    @property
    def fqn(self) -> str:
        """Fully qualified name of the element (read-only).

        The fully qualified name (FQN) represents the containment hierarchy. It
        consists of the containing reactor's FQN plus the element's name
        separated by a ``.``. For top-level reactors (those contained by the
        environment), the FQN is equal to the name.
        """
        return self.__sdk_instance.fqn

    def add_attribute(self, key: str, value: str | bool | int | float) -> None:
        """Annotate the element with an attribute.

        Adding the attribute only succeeds, if the given key has not been set
        before on the same element. Elements inherit the attributes of their
        container.

        See :ref:`attributes` for more information.

        Args:
            key: The name of the attribute to add
            value: The value of the attribute to add

        Raises:
            KeyError: If the attribute key was added before.
            ValidationError: If called once execution has started.
        """
        _check_type(key, str, param="key", func="Element.add_attribute")
        _check_type(
            value, (str, bool, int, float), param="value", func="Element.add_attribute"
        )
        result = self.__sdk_instance.add_attribute(key, value)
        if not result:
            raise KeyError("Overwriting an existing attribute is not permitted.")

    def add_attributes(self, attributes: dict[str, str | bool | int | float]) -> None:
        """Annotate the element with multiple attributes.

        Attributes apply per key. Each attribute is added only if its key has
        not been set before on the same element. Attributes with rejected keys
        do not prevent the remaining attributes from being added.

        See :ref:`attributes` for more information.

        Args:
            attributes: A map of attribute names and their values to be added.

        Raises:
            KeyError: If any attribute key was added before.
            ValidationError: If called once execution has started.
        """
        _check_attributes(attributes, func="Element.add_attributes")
        result = self.__sdk_instance.add_attributes(attributes)
        if not result:
            raise KeyError("Overwriting an existing attribute is not permitted.")


class ElementDeclaration(Generic[Elem]):
    """The base class of element declarations.

    It implements the Python descriptor protocol: assigned as a class
    attribute of a reactor, it creates and names the element when the reactor
    is instantiated.

    Args:
        initializer: a callable that can be used to create the element
        attributes: dictionary of attributes to add to the element
    """

    def __init__(
        self,
        initializer: Callable[[str, "Reactor"], Elem],
        attributes: AttributeMap | None = None,
    ) -> None:
        self.__name: str | None = None
        self.__initializer = initializer
        self.__attributes = attributes

    def __set_name__(self, reactor_cls: type[Any], name: str) -> None:
        """Record the element name and register the declaration with the reactor class.

        This is called implicitly when assigning an instance of
        `ElementDeclaration` to a class attribute.
        """
        assert not self.__name
        if not issubclass(reactor_cls, Reactor):
            raise TypeError(
                f"Cannot declare the element {name!r} in the class "
                f"{reactor_cls.__qualname__!r}. Elements may only be "
                "declared in subclasses of xronos.Reactor."
            )
        self.__name = name
        reactor_cls._register_element_declaration(self)

    @overload
    def __get__(self, reactor: "Reactor", _: type) -> Elem: ...
    @overload
    def __get__(self, reactor: None, _: type) -> Self: ...

    def __get__(self, reactor: "Reactor | None", _: type) -> Elem | Self:
        """Return the described element.

        Returns:
            The element when called on an object or `self` when called on a class.
        """
        if not reactor:
            return self
        return cast(Elem, reactor._get_element(self._name))

    @property
    def _name(self) -> str:
        if not self.__name:
            raise RuntimeError(
                "The element declaration is not registered with a reactor "
                "class. Elements must be declared as class attributes "
                "of a subclass of xronos.Reactor."
            )
        return self.__name

    def _create_instance(self, reactor: "Reactor") -> Elem:
        """Return an instance of the described element.

        Args:
            reactor: the containing `Reactor`
        """
        instance = self.__initializer(self._name, reactor)
        if self.__attributes:
            instance.add_attributes(self.__attributes)
        return instance


class EventSource(Element, Generic[T]):
    """An element that may emit events and act as reaction trigger."""


class Startup(EventSource[None]):
    """An event source that emits one event as execution begins.

    Can be used as a reaction :class:`Trigger`.
    """


class Shutdown(EventSource[None]):
    """An event source that emits one event before execution ends.

    Can be used as a reaction :class:`Trigger`, or as a :class:`ShutdownEffect` to
    stop the application.
    """


class PeriodicTimer(EventSource[None]):
    """An element that emits events in regular intervals.

    Can be used as a reaction :class:`Trigger`.

    This class is not intended to be instantiated directly. Use
    :class:`PeriodicTimerDeclaration` instead.
    """

    @property
    def period(self) -> datetime.timedelta:
        """The delay in between two events emitted by the timer (read-write).

        Raises:
            RuntimeError: When set during application execution.
        """
        return self.__sdk_instance.period()

    @period.setter
    def period(self, value: datetime.timedelta) -> None:
        _check_assigned_type(value, datetime.timedelta, prop="PeriodicTimer.period")
        self.__sdk_instance.set_period(value)

    @property
    def offset(self) -> datetime.timedelta:
        """The delay between :attr:`~Reactor.startup` and the first event emitted by the timer (read-write).

        Raises:
            RuntimeError: When set during application execution.
        """  # noqa: E501
        return self.__sdk_instance.offset()

    @offset.setter
    def offset(self, value: datetime.timedelta) -> None:
        _check_assigned_type(value, datetime.timedelta, prop="PeriodicTimer.offset")
        self.__sdk_instance.set_offset(value)

    @property
    def __sdk_instance(self) -> sdk.PeriodicTimer:
        return self._get_sdk_instance(sdk.PeriodicTimer)


class PeriodicTimerDeclaration(ElementDeclaration[PeriodicTimer]):
    """A declaration for a :class:`PeriodicTimer`.

    Args:
        period: The delay in between two events emitted by the timer (optional).
        offset: The delay between the :attr:`~Reactor.startup` event
            and the first event emitted by the timer (optional).
        attributes: A dict of attributes annotating the timer (optional).
    """

    def __init__(
        self,
        period: datetime.timedelta = datetime.timedelta(0),
        offset: datetime.timedelta = datetime.timedelta(0),
        attributes: AttributeMap | None = None,
    ) -> None:
        func = "PeriodicTimerDeclaration"
        _check_type(period, datetime.timedelta, param="period", func=func)
        _check_type(offset, datetime.timedelta, param="offset", func=func)
        _check_attributes(attributes, func=func)
        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> PeriodicTimer:
            context = reactor._context(source_location)
            sdk_timer = sdk.PeriodicTimer(name, context, period, offset)
            return PeriodicTimer(sdk_timer)

        super().__init__(initialize, attributes)


class InputPort(EventSource[T]):
    """An element for receiving messages from other reactors.

    Input ports can be used as a reaction :class:`Trigger`
    and provide an interface for reactors to receive messages from other
    reactors.

    Input ports may be connected to other ports so that messages are forwarded
    automatically (see :meth:`Environment.connect` and :meth:`Reactor.connect`).

    Reactions of other reactors may also use input ports as a
    :class:`PortEffect` allowing an external reaction handler to send messages
    directly to the port.

    This class is not intended to be instantiated directly. Use
    :class:`InputPortDeclaration` instead.

    Type Parameters:
        T: The value type associated with messages.
    """


class InputPortDeclaration(ElementDeclaration[InputPort[T]]):
    """A declaration for an :class:`InputPort[T]<InputPort>`.

    Args:
        attributes: A dict of attributes annotating the input port (optional).

    Type Parameters:
        T: The value type associated with messages.
    """

    def __init__(self, attributes: AttributeMap | None = None) -> None:
        _check_attributes(attributes, func="InputPortDeclaration")
        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> InputPort[T]:
            context = reactor._context(source_location)
            return InputPort(sdk.InputPort(name, context))

        super().__init__(initialize, attributes)


class OutputPort(EventSource[T]):
    """An element for sending messages to other reactors.

    Output ports can be used as a :class:`PortEffect` and provide an interface
    for reactors to send messages to other reactors.

    Output ports may be connected to other ports so that messages are forwarded
    automatically (see :meth:`Environment.connect` and :meth:`Reactor.connect`).

    Other reactors may also use output ports as a reaction :class:`Trigger`
    allowing an external reaction handler to receive messages directly from the
    port.

    This class is not intended to be instantiated directly. Use
    :class:`OutputPortDeclaration` instead.

    Type Parameters:
        T: The value type associated with messages.
    """


class OutputPortDeclaration(ElementDeclaration[OutputPort[T]]):
    """A declaration for an :class:`OutputPort[T]<OutputPort>`.

    Args:
        attributes: A dict of attributes annotating the output port (optional).

    Type Parameters:
        T: The type of values carried by the port's messages.
    """

    def __init__(self, attributes: AttributeMap | None = None) -> None:
        _check_attributes(attributes, func="OutputPortDeclaration")
        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> OutputPort[T]:
            context = reactor._context(source_location)
            return OutputPort(sdk.OutputPort(name, context))

        super().__init__(initialize, attributes)


def _sdk_port(
    port: "InputPort[Any] | OutputPort[Any]",
) -> "sdk.InputPort | sdk.OutputPort":
    """Return the SDK port wrapped by a Python port."""
    if isinstance(port, InputPort):
        return port._get_sdk_instance(sdk.InputPort)
    return port._get_sdk_instance(sdk.OutputPort)


class ProgrammableTimer(EventSource[T]):
    """An event source that emits events scheduled by a reaction handler.

    A programmable timer emits each event at the scheduling handler's current
    time plus a chosen delay. It can be used both as a reaction
    :class:`Trigger` and as a :class:`ProgrammableTimerEffect`.

    Type Parameters:
        T: The value type associated with events emitted by the programmable
           timer.
    """


class ProgrammableTimerDeclaration(ElementDeclaration[ProgrammableTimer[T]]):
    """A declaration for a :class:`ProgrammableTimer[T]<ProgrammableTimer>`.

    Args:
        attributes: A dict of attributes annotating the
            programmable timer (optional).

    Type Parameters:
        T: The value type associated with events emitted by the programmable
           timer.
    """

    def __init__(self, attributes: AttributeMap | None = None) -> None:
        _check_attributes(attributes, func="ProgrammableTimerDeclaration")
        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> ProgrammableTimer[T]:
            context = reactor._context(source_location)
            return ProgrammableTimer(sdk.ProgrammableTimer(name, context))

        super().__init__(initialize, attributes)


class TriggerStatus(enum.Enum):
    """The outcome of a :meth:`PhysicalEvent.trigger` attempt."""

    ACCEPTED = 0
    """The runtime accepted the event and it is queued for processing."""

    NOT_STARTED = 1
    """The application has not yet started and the event was dropped."""

    STOPPED = 2
    """The application shuts down before it can process the event, and the event
    was dropped."""

    UNKNOWN = 3
    """The runtime reported a status that this SDK version does not recognize;
    the event was dropped."""


class PhysicalEvent(EventSource[T]):
    """An element for receiving events from external sources.

    Physical events carry input arriving from outside the application, for
    example from a sensor thread, into it. The timestamp of each event is the
    wall-clock time at which its input arrived.

    Can be used as a reaction :class:`Trigger` allowing the reaction handler to
    read the associated value.

    Type Parameters:
        T: The type of values carried by emitted events.
    """

    def trigger(self, value: T) -> TriggerStatus:
        """Emit a new event with an associated value and trigger reactions.

        The event will be assigned a timestamp equal to the current wall-clock
        time.

        Args:
            value: The value to be associated with the emitted event.

        Returns:
            The outcome of the attempt. :attr:`TriggerStatus.ACCEPTED` on success.
        """
        return TriggerStatus(self._get_sdk_instance(sdk.PhysicalEvent).trigger(value))


class PhysicalEventDeclaration(ElementDeclaration[PhysicalEvent[T]]):
    """A declaration for a :class:`PhysicalEvent[T]<PhysicalEvent>`.

    Args:
        attributes: A dict of attributes annotating the physical event (optional).

    Type Parameters:
        T: The type of values carried by emitted events.
    """

    def __init__(self, attributes: AttributeMap | None = None) -> None:
        _check_attributes(attributes, func="PhysicalEventDeclaration")
        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> PhysicalEvent[T]:
            context = reactor._context(source_location)
            return PhysicalEvent(sdk.PhysicalEvent(name, context))

        super().__init__(initialize, attributes)


class Metric(Element):
    """An element for recording numeric values over time.

    A reaction handler records values through a :class:`MetricEffect`. The
    metric carries a description and an optional unit, and the recorded values
    are part of the application's telemetry.

    This class is not intended to be instantiated directly. Use
    :class:`MetricDeclaration` instead.
    """

    @property
    def description(self) -> str:
        """Description of the metric (read-only)."""
        return self.__sdk_instance.description

    @property
    def unit(self) -> str:
        """Unit of the metric (read-only)."""
        return self.__sdk_instance.unit

    @property
    def __sdk_instance(self) -> sdk.Metric:
        return self._get_sdk_instance(sdk.Metric)


class MetricDeclaration(ElementDeclaration[Metric]):
    """A declaration for a :class:`Metric`.

    Args:
        description: A description of the metric.
        unit: The unit of the metric.
        attributes: A dict of attributes annotating the metric.
    """

    def __init__(
        self,
        description: str,
        unit: str | None = None,
        attributes: AttributeMap | None = None,
    ) -> None:
        func = "MetricDeclaration"
        _check_type(description, str, param="description", func=func)
        if unit is not None:
            _check_type(unit, str, param="unit", func=func)
        _check_attributes(attributes, func=func)
        if unit is None:
            unit = ""

        source_location = get_source_location()

        def initialize(name: str, reactor: "Reactor") -> Metric:
            context = reactor._context(source_location)
            return Metric(sdk.Metric(name, context, description, unit))

        super().__init__(initialize, attributes)


class Environment:
    """The entry point for assembling and executing applications.

    The environment creates and contains top-level reactors, connects them, and
    executes the application.

    Args:
        fast: If set to `True`, enables a special mode of execution that skips
            waiting between executing events and instead processes events as
            fast as possible. This is relevant for testing. (optional)
        timeout: The elapsed time at which the environment requests shutdown.
            When the application reaches it, :attr:`~xronos.Reactor.shutdown`
            emits its event and the application terminates. This is mostly
            useful for testing. (optional)
    """

    def __init__(
        self, fast: bool = False, timeout: datetime.timedelta | None = None
    ) -> None:
        if timeout is not None:
            _check_type(
                timeout, datetime.timedelta, param="timeout", func="Environment"
            )
        if timeout:
            self.__sdk_env = sdk.Environment(
                fast, render_reactor_graph=True, timeout=timeout
            )
        else:
            self.__sdk_env = sdk.Environment(fast, render_reactor_graph=True)

        #: The reactors that `create_reactor` created.
        self.__reactors = list["Reactor"]()

    @overload
    def connect(
        self,
        from_: OutputPort[T],
        to: InputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...
    @overload
    def connect(
        self,
        from_: OutputPort[T],
        to: OutputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...
    @overload
    def connect(
        self,
        from_: InputPort[T],
        to: InputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...

    def connect(
        self,
        from_: InputPort[T] | OutputPort[T],
        to: InputPort[T] | OutputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None:
        """Connect two ports.

        Creates a new connection from the port given in ``from_`` to the port
        given in ``to``.

        If ``delay`` is ``None`` messages are delivered without a delay.
        This means that the timestamp at which the message is received is the
        same as the timestamp at which it was sent.

        If ``delay`` is set messages are delivered with a delay. This means
        that the timestamp at which the message is received is the timestamp at
        which it was sent plus delay.

        A port may feed several connections but receives through at most one.
        The environment connects only ports of top-level reactors.

        Args:
            from_(InputPort[T] | OutputPort[T]): The port to connect from.
            to(InputPort[T] | OutputPort[T]): The port to connect to.
            delay(~datetime.timedelta | None): The delay to apply to messages.
                (optional)

        Raises:
            ValidationError: If an invalid connections is created.
        """
        func = "Environment.connect"
        _check_type(from_, (InputPort, OutputPort), param="from_", func=func)
        _check_type(to, (InputPort, OutputPort), param="to", func=func)
        if delay is not None:
            _check_type(delay, datetime.timedelta, param="delay", func=func)
        from_port = _sdk_port(from_)
        to_port = _sdk_port(to)
        if delay is None:
            self.__sdk_env.connect(from_port, to_port)
        else:
            self.__sdk_env.connect_delayed(from_port, to_port, delay)

    def create_reactor(
        self,
        name: str,
        reactor_class: Callable[P, R],
        *args: P.args,
        **kwargs: P.kwargs,
    ) -> R:
        """Create a top-level reactor.

        A factory method for instantiating a reactor contained by the environment.

        Args:
            name: Name of the reactor to be instantiated.
            reactor_class(type): The reactor class to be instantiated. Must be
               a subclass of :class:`~xronos.Reactor`.
            args(~typing.Any): Arguments to be passed to the ``__init__``
                method of ``reactor_class``.
            kwargs(~typing.Any): Keyword arguments to be passed to the
                ``__init__`` method of ``reactor_class``.

        Returns:
            ``reactor_class``:
                 An instance of the class provided in the ``reactor_class``
                 argument.
        """
        # We annotate `reactor_class` as a callable that returns an R to infer
        # the parameters of the init method. `reactor_class` is expected to be
        # a concrete reactor class. The Callable is needed to correctly infer
        # the types of all args and kwargs and support type checking any calls
        # to this method.
        func = "Environment.create_reactor"
        _check_type(name, str, param="name", func=func)
        checked_class = Reactor._checked_cast_to_subclass(reactor_class, func)
        context = self.__sdk_env.context(get_source_location())
        return checked_class._create_instance(
            name, context, self.__reactors, *args, **kwargs
        )

    def execute(self) -> None:
        """Execute the application.

        Initiates the execution of an application. :attr:`~xronos.Reactor.startup`
        emits an event in every reactor, and the runtime starts processing
        reactions.

        Returns when the application terminates. The application
        terminates when there are no more events, after calling
        :meth:`~xronos.ShutdownEffect.trigger_shutdown()` on a
        :class:`ShutdownEffect`, or when it reaches the ``timeout``
        configured on the environment.

        An exception raised by a reaction handler also terminates the application.
        The runtime then stops invoking reaction handlers; a handler that is
        about to start may still run. Shutdown reactions run in any case, and
        :meth:`execute` reraises the first exception.

        Raises:
            ValidationError: When the application is invalid or reaches an invalid
                state.
        """
        return self.__sdk_env.execute()

    def enable_telemetry(
        self, application_name: str = "xronos", endpoint: str = "localhost:4317"
    ) -> None:
        """Enable collecting and sending telemetry data from the application.

        See :ref:`telemetry` and  :ref:`dashboard` for more information on
        producing, collecting and visualizing telemetry data.

        Args:
            application_name: The name of the application as it should appear
                in the telemetry metadata.
            endpoint: The network endpoint to send telemetry data to. This is
                typically port 4317 on the host running the :ref:`dashboard`.
        """
        return self.__sdk_env.enable_telemetry(application_name, endpoint)


class Reactor(Element):
    """An abstract reactor that can be subclassed to define new reactors."""

    def __pre_init(
        self, name: str, context: sdk.EnvironmentContext | sdk.ReactorContext
    ) -> None:
        self.__name = name
        self.__container_context = context

    def __init__(self) -> None:
        if not hasattr(self, "_Reactor__name") or not hasattr(
            self, "_Reactor__container_context"
        ):
            raise TypeError(
                "Reactors may not be instantiated directly. "
                "Use create_reactor() instead."
            )

        super().__init__(
            sdk.Reactor(
                self.__name,
                self.__container_context,
                _weak_method(
                    self._assemble,
                    f"Reactor {self.__name} was freed before the runtime assembled it.",
                ),
            )
        )
        self.__initialized = True

        #: Dictionary of contained elements
        self.__elements: dict[str, Element] = {}
        # Create a dict of uniquely named element declarations. This allows
        # classes to override declarations in the base class.
        unique_element_declarations = {
            desc._name: desc for desc in type(self).__element_declarations
        }
        # Initialize all contained elements
        for name, desc in unique_element_declarations.items():
            self.__elements[name] = desc._create_instance(self)

        #: The reactors that `create_reactor` created.
        self.__reactors = list["Reactor"]()

    @property
    def __sdk_instance(self) -> sdk.Reactor:
        return self._get_sdk_instance(sdk.Reactor)

    @classmethod
    def _create_instance(
        cls,
        name: str,
        context: sdk.EnvironmentContext | sdk.ReactorContext,
        container_reactors: list["Reactor"],
        /,
        *args: Any,
        **kwargs: Any,
    ) -> Self:
        reactor = cls.__new__(cls, *args, **kwargs)
        reactor.__pre_init(name, context)
        # Once `super().__init__()` returns, the runtime executes the reactor
        # even if the rest of `__init__` raises. The runtime holds the reactor
        # only weakly, so the container must hold it before `__init__` runs.
        container_reactors.append(reactor)
        reactor.__init__(*args, **kwargs)
        if not hasattr(reactor, "_Reactor__initialized"):
            raise TypeError(
                "super().__init__() must be called when overriding __init__ of Reactor."
            )
        return reactor

    @staticmethod
    def _checked_cast_to_subclass(obj: Callable[..., R], func: str) -> type[R]:
        """Enforce that the given callable is also a subclass of `Reactor`."""
        # `obj` might be a generic type. We try to get the origin type. If this
        # succeeds its a generic type and we continue with origin, otherwise we
        # continue with obj.
        origin = get_origin(obj)
        cls = origin if origin else obj

        if isinstance(cls, type) and issubclass(cls, Reactor):
            return cast(type[R], obj)

        if isinstance(cls, type):
            received = f"the class {cls.__name__}"
        else:
            type_name = type(obj).__name__
            received = f"{_article(type_name)} {type_name}"
        raise TypeError(
            f"The argument 'reactor_class' to {func}() must be a subclass of "
            f"Reactor, but got {received}."
        )

    @classmethod
    def __init_subclass__(cls) -> None:
        """Initialize any subclass of `Reactor`."""
        super().__init_subclass__()
        cls.__check_for_wrapped_declarations()
        cls.__init_attributes()

    @classmethod
    def __check_for_wrapped_declarations(cls) -> None:
        """Reject element declarations wrapped in a staticmethod or classmethod.

        A staticmethod or classmethod wrapper does not forward __set_name__,
        so a wrapped declaration would never register and its element would be
        dropped silently.
        """
        for name, value in cls.__dict__.items():
            if not isinstance(value, (staticmethod, classmethod)):
                continue
            wrapper = cast("staticmethod[..., Any] | classmethod[Any, ..., Any]", value)
            if isinstance(wrapper.__func__, ElementDeclaration):
                raise TypeError(
                    f"The element {name!r} in class {cls.__qualname__!r} "
                    "is wrapped in a staticmethod or classmethod. Remove the "
                    "staticmethod or classmethod decorator."
                )

    @classmethod
    def __init_attributes(cls):
        """Initialize required class attributes.

        This is used to ensure that each subclass keeps track of its
        reactions individually.
        """
        if "_Reactor__element_declarations" not in cls.__dict__:
            #: List of element declarations
            cls.__element_declarations = cls.__get_base_element_declarations()

    @classmethod
    def __get_base_element_declarations(cls) -> list["ElementDeclaration[Any]"]:
        """Retrieve the element declarations of all base classes."""
        declarations = list["ElementDeclaration[Any]"]()
        base = cls.__get_base_reactor()
        if base:
            for desc in base.__element_declarations:
                declarations.append(desc)
        return declarations

    @classmethod
    def _register_element_declaration(cls, declaration: "ElementDeclaration[Any]"):
        """Register an element declaration."""
        # need to initialize the class attributes as this is called from
        # __set_name__ which is called before __init_submodules.
        cls.__init_attributes()
        assert declaration not in cls.__element_declarations
        cls.__element_declarations.append(declaration)

    def _get_element(self, name: str) -> Element:
        if not hasattr(self, "_Reactor__initialized"):
            raise TypeError(
                "When overriding __init__ of Reactor, super().__init__() "
                "must be called before any elements are accessed."
            )

        return self.__elements[name]

    def _register_dynamic_element(self, name: str, element: Element) -> None:
        """Register a dynamically created element with this reactor.

        Keeps a reference to the element (so the Python wrapper outlives the
        call that created it) and guards against name collisions on the Python
        side. The underlying C++ runtime additionally rejects duplicate names
        with an :class:`InvalidNameError` while the element is constructed,
        before this method runs.

        This is an implementation detail of the experimental dynamic element
        creation API (see :mod:`xronos.experimental`).
        """
        if not hasattr(self, "_Reactor__initialized"):
            raise TypeError(
                "When overriding __init__ of Reactor, super().__init__() "
                "must be called before any elements are created."
            )
        if name in self.__elements:
            raise KeyError(f"An element named '{name}' already exists.")
        self.__elements[name] = element

    @classmethod
    def __get_base_reactor(cls) -> type["Reactor"] | None:
        """Check bases for other reactor classes.

        Returns:
            The base reactor class of the reactor class currently under
            construction, or None if none is found
        Throws:
            NotImplementedError if the reactor class currently under
            construction inherits from multiple reactor classes.
        """
        base_reactor_cls = None
        for base in cls.__bases__:
            if issubclass(base, Reactor) and base is not Reactor:
                if base_reactor_cls is not None:
                    raise NotImplementedError(
                        "Multiple inheritance for reactor classes is currently not "
                        + "supported!"
                    )
                base_reactor_cls = base
        return base_reactor_cls

    @property
    def startup(self) -> Startup:
        """Startup event source.

        Emits one event as execution begins.
        """
        return Startup(self.__sdk_instance.startup)

    @property
    def shutdown(self) -> Shutdown:
        """Shutdown event source.

        Emits one event before execution ends. The reactions it triggers may run
        even if the reactor's startup reactions did not.
        """
        return Shutdown(self.__sdk_instance.shutdown)

    def _assemble(self) -> None:
        for _, elem in self.__elements.items():
            if isinstance(elem, Reaction):
                elem._assemble()

    def _context(self, source_location: sdk.SourceLocation) -> sdk.ReactorContext:
        return self.__sdk_instance.context(source_location)

    def _add_reaction(
        self,
        name: str,
        declaration: "Callable[[sdk.Reaction], Callable[[], None]]",
        source_location: sdk.SourceLocation,
        deadline: datetime.timedelta | None = None,
    ) -> "Reaction":
        sdk_reaction = self.__sdk_instance.add_reaction(name, deadline, source_location)
        return Reaction(
            sdk_reaction, lambda: declaration(sdk_reaction), source_location
        )

    @overload
    def connect(
        self,
        from_: OutputPort[T],
        to: InputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...
    @overload
    def connect(
        self,
        from_: OutputPort[T],
        to: OutputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...
    @overload
    def connect(
        self,
        from_: InputPort[T],
        to: InputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None: ...

    def connect(
        self,
        from_: InputPort[T] | OutputPort[T],
        to: InputPort[T] | OutputPort[T],
        delay: datetime.timedelta | None = None,
    ) -> None:
        """Connect two ports.

        Creates a new connection from the port given in ``from_`` to the port
        given in ``to``.

        If ``delay`` is ``None`` messages are delivered without a delay.
        This means that the timestamp at which the message is received is the
        same as the timestamp at which it was sent.

        If ``delay`` is set messages are delivered with a delay. This means
        that the timestamp at which the message is received is the timestamp at
        which it was sent plus delay.

        A port may feed several connections but receives through at most one.
        A reactor connects only its own ports and those of the reactors it
        directly contains, never deeper or across.

        Also see `Environment.connect`.

        Args:
            from_(InputPort[T] | OutputPort[T]): The port to connect from.
            to(InputPort[T] | OutputPort[T]): The port to connect to.
            delay(~datetime.timedelta | None): The delay to apply to messages.
                (optional)

        Raises:
            ValidationError: If an invalid connections is created.
        """
        func = "Reactor.connect"
        _check_type(from_, (InputPort, OutputPort), param="from_", func=func)
        _check_type(to, (InputPort, OutputPort), param="to", func=func)
        if delay is not None:
            _check_type(delay, datetime.timedelta, param="delay", func=func)
        from_port = _sdk_port(from_)
        to_port = _sdk_port(to)
        if delay is None:
            self.__sdk_instance.connect(from_port, to_port)
        else:
            self.__sdk_instance.connect_delayed(from_port, to_port, delay)

    def create_reactor(
        self,
        name: str,
        reactor_class: Callable[P, R],
        *args: P.args,
        **kwargs: P.kwargs,
    ) -> R:
        """Create a contained reactor.

        A factory method for instantiating and registering a new contained reactor.
        In contrast to :meth:`Environment.create_reactor`, the newly created reactor
        is contained by ``self``.

        Args:
            name: Name of the reactor to be instantiated.
            reactor_class(type): The reactor class to be instantiated. Must be
               a subclass of :class:`~xronos.Reactor`.
            args(~typing.Any): Arguments to be passed to the ``__init__``
                method of ``reactor_class``.
            kwargs(~typing.Any): Keyword arguments to be passed to the
                ``__init__`` method of ``reactor_class``.

        Returns:
            ``reactor_class``:
                 An instance of the class provided in the ``reactor_class``
                 argument.
        """
        # We annotate `reactor_class` as a callable that returns an R to infer
        # the parameters of the init method. `reactor_class` is expected to be
        # a concrete reactor class. The Callable is needed to correctly infer
        # the types of all args and kwargs and support type checking any calls
        # to this method.
        func = "Reactor.create_reactor"
        _check_type(name, str, param="name", func=func)
        checked_class = Reactor._checked_cast_to_subclass(reactor_class, func)
        context = self._context(get_source_location())
        return checked_class._create_instance(
            name, context, self.__reactors, *args, **kwargs
        )


class AbsentError(Exception):
    """Indicates an attempt to read a value that is absent.

    See :meth:`Trigger.get`.
    """


class Trigger(Generic[T]):
    """A reaction's trigger, declared on an event source.

    Through it the handler tests whether an event is present and reads its
    value.

    This class is not intended to be instantiated directly. Use
    :meth:`~xronos.ReactionContext.add_trigger` instead.
    """

    def __init__(self, sdk_trigger: sdk.Trigger | sdk.VoidTrigger) -> None:
        self.__sdk_trigger = sdk_trigger

    def is_present(self) -> bool:
        """Check if an event is currently present."""
        return self.__sdk_trigger.is_present()

    def get(self) -> T:
        """Get the value of a currently present event.

        Raises:
            AbsentError: If called and :meth:`is_present` returns ``False``.
        """
        if not self.is_present():
            raise AbsentError(
                "Tried to read a value from an element, but there is no present event."
            )

        if isinstance(self.__sdk_trigger, sdk.Trigger):
            return cast(T, self.__sdk_trigger.get())
        return cast(T, None)


class PortEffect(Generic[T]):
    """A reaction's effect on an :class:`InputPort` or :class:`OutputPort`.

    Through it the handler sets the port's value, sending a message to
    connected ports.

    This class is not intended to be instantiated directly. Use
    :meth:`~xronos.ReactionContext.add_effect` instead.

    Type Args:
        T: The value type associated with the port.
    """

    def __init__(self, sdk_effect: sdk.PortEffect) -> None:
        self.__sdk_effect = sdk_effect

    def set(self, value: T) -> None:
        """Write a value to the port sending a message to connected ports.

        May be called multiple times, but at most one value is sent to
        connected ports. When called repeatedly at a given timestamp, the
        previous value is overwritten.

        Args:
            value: The value to be written to the referenced port.

        Raises:
            ValidationError: If called before execution has started.
        """
        self.__sdk_effect.set(value)

    def is_present(self) -> bool:
        """Check if an event is currently present."""
        return self.__sdk_effect.is_present()

    def get(self) -> T:
        """Get a previously set value.

        Returns:
            The current value if an event is present.

        Raises:
            AbsentError: If called and :meth:`is_present` returns ``False``.
        """
        if not self.is_present():
            raise AbsentError(
                "Tried to read a value from an element, but there is no present event."
            )

        return cast(T, self.__sdk_effect.get())


class ProgrammableTimerEffect(Generic[T]):
    """A reaction's effect on a :class:`ProgrammableTimer`.

    Through it the handler schedules events.

    This class is not intended to be instantiated directly. Use
    :meth:`~xronos.ReactionContext.add_effect` instead.

    Type Args:
        T: The value type associated with the programmable timer.
    """

    def __init__(self, sdk_effect: sdk.ProgrammableTimerEffect) -> None:
        self.__sdk_effect = sdk_effect

    def schedule(
        self, value: T, delay: datetime.timedelta = datetime.timedelta(0)
    ) -> None:
        """Schedule a future event.

        The timer emits the event at the current time plus ``delay``.

        Args:
            value: The value to be associated with the event.
            delay: The delay from the current time to the event's timestamp.

        Raises:
            ValidationError: If called before execution has started.
        """
        _check_type(
            delay,
            datetime.timedelta,
            param="delay",
            func="ProgrammableTimerEffect.schedule",
        )
        self.__sdk_effect.schedule(value, delay)


class MetricEffect:
    """A reaction's effect on a :class:`Metric`.

    Through it the handler records values.

    This class is not intended to be instantiated directly. Use
    :meth:`~xronos.ReactionContext.add_effect` instead.
    """

    def __init__(self, sdk_metric: sdk.MetricEffect) -> None:
        self.__sdk_metric = sdk_metric

    def record(self, value: int | float) -> None:
        """Record a value at the current timestamp.

        Args:
            value: The value to be recorded.

        Raises:
            ValidationError: If called before execution has started.
        """
        _check_type(value, (int, float), param="value", func="MetricEffect.record")
        self.__sdk_metric.record(value)


class ShutdownEffect:
    """A reaction's effect on :class:`Shutdown`.

    Through it the handler requests that the application stop.

    This class is not intended to be instantiated directly. Use
    :meth:`~xronos.ReactionContext.add_effect` instead.
    """

    def __init__(self, sdk_shutdown: sdk.ShutdownEffect) -> None:
        self.__sdk_shutdown = sdk_shutdown

    def trigger_shutdown(self) -> None:
        """Terminate the currently running application.

        Terminates a running application at the next convenience. After completing all
        currently active reactions, shutdown emits its event in every reactor. Once
        all reactions triggered by shutdown are processed, the application
        terminates.

        Raises:
            ValidationError: If called before execution has started.
        """
        self.__sdk_shutdown.trigger_shutdown()


class ReactionContext:
    """A reaction's context, through which it declares its triggers and effects.

    An instance is passed automatically to any method decorated with
    :deco:`reaction` or :deco:`reaction_with_deadline`. It also carries the
    reaction-scoped timing API.
    The reaction handler may capture the context object in its closure to access
    the timing API during execution.

    .. note::
        The timing attributes are only meaningful while the reaction handler
        executes. They remain accessible during the reaction declaration, but
        there they return defined placeholders that must not be relied upon.
    """

    def __init__(self, sdk_reaction: sdk.Reaction) -> None:
        self.__context = sdk_reaction.context()
        self.__sdk_reaction = sdk_reaction

    def add_trigger(self, event_source: EventSource[T]) -> Trigger[T]:
        """Declare a reaction trigger.

        The reaction handler is invoked once per timestamp at which any of the
        reaction's triggers emits an event.

        Args:
            event_source: The event source to declare as the reaction trigger.

        Returns:
            A new trigger object that can be used by the reaction handler to
            check presence and read values.
        """
        _check_type(
            event_source,
            EventSource,
            param="event_source",
            func="ReactionContext.add_trigger",
        )
        sdk_element = event_source._get_sdk_instance(sdk.Element)
        if isinstance(sdk_element, sdk.PeriodicTimer | sdk.Startup | sdk.Shutdown):
            sdk_trigger = sdk.VoidTrigger(sdk_element, self.__context)
        else:
            # Every concrete event source wraps one of these SDK types.
            assert isinstance(
                sdk_element,
                sdk.InputPort
                | sdk.OutputPort
                | sdk.PhysicalEvent
                | sdk.ProgrammableTimer,
            )
            sdk_trigger = sdk.Trigger(sdk_element, self.__context)

        return Trigger(sdk_trigger)

    @overload
    def add_effect(self, target: InputPort[T] | OutputPort[T]) -> PortEffect[T]: ...

    @overload
    def add_effect(
        self, target: ProgrammableTimer[T]
    ) -> ProgrammableTimerEffect[T]: ...

    @overload
    def add_effect(self, target: Metric) -> MetricEffect: ...

    @overload
    def add_effect(self, target: Shutdown) -> ShutdownEffect: ...

    def add_effect(
        self,
        target: InputPort[T] | OutputPort[T] | ProgrammableTimer[T] | Metric | Shutdown,
    ) -> PortEffect[T] | ProgrammableTimerEffect[T] | MetricEffect | ShutdownEffect:
        """Declare a reaction effect.

        An effect lets the reaction handler produce events or values on the
        element: a port to set, a programmable timer to schedule, a metric to
        record, or shutdown to request. Declaring an effect alone never invokes
        the handler.

        Args:
            target: The element to declare as the reaction effect.

        Returns:
            A new effect object that can be used by the reaction handler to
            write to ports or schedule events.
        """
        if isinstance(target, InputPort | OutputPort):
            return PortEffect(sdk.PortEffect(_sdk_port(target), self.__context))
        if isinstance(target, ProgrammableTimer):
            sdk_timer = target._get_sdk_instance(sdk.ProgrammableTimer)
            return ProgrammableTimerEffect(
                sdk.ProgrammableTimerEffect(sdk_timer, self.__context)
            )
        if isinstance(target, Metric):
            sdk_metric = target._get_sdk_instance(sdk.Metric)
            return MetricEffect(sdk.MetricEffect(sdk_metric, self.__context))
        if isinstance(target, Shutdown):  # type: ignore [reportUnnecessaryIsInstance]
            sdk_shutdown = target._get_sdk_instance(sdk.Shutdown)
            return ShutdownEffect(sdk.ShutdownEffect(sdk_shutdown, self.__context))
        raise _type_error(
            "The argument 'target' to ReactionContext.add_effect()",
            (InputPort, OutputPort, ProgrammableTimer, Metric, Shutdown),
            target,
        )

    @property
    def current_time(self) -> datetime.datetime:
        """The current time as provided by the internal clock (read-only).

        This does not read wall-clock time. The Xronos runtime uses an internal
        clock to control how an application advances, and the current time is
        the reading of that clock, equal to the timestamp of the triggering
        events. The internal clock does not advance while a reaction handler
        executes, so this value does not change while the handler runs: any two
        reads within the same handler return the same value.

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        If the application is not yet executing (for example, when accessed during
        reaction declaration), this returns a default value: the epoch.
        """
        return self.__sdk_reaction.current_time()

    @property
    def lag(self) -> datetime.timedelta:
        """The current lag (read-only).

        The lag is the difference between wall-clock time and the current time
        (wall-clock now minus :attr:`current_time`). It relates the internal
        clock to the advancing wall clock and therefore changes while the
        handler runs: the current time does not advance, but the wall clock
        does, so the lag measures how far the wall clock has run ahead of the
        internal clock. It shows how far the execution of reactions lags
        behind the events it processes.

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        If the application is not yet executing (for example, when accessed during
        reaction declaration), this returns a default value: zero.
        """
        return self.__sdk_reaction.lag()

    @property
    def elapsed_time(self) -> datetime.timedelta:
        """How far the internal clock has advanced since startup (read-only).

        This is the difference between :attr:`current_time` and the timestamp
        of the startup events. It is measured on the internal clock and does not
        depend on wall-clock time. Like :attr:`current_time`, it does
        not change while the handler runs.

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        If the application is not yet executing (for example, when accessed during
        reaction declaration), this returns a default value: zero.
        """
        return self.__sdk_reaction.elapsed_time()

    @property
    def deadline(self) -> datetime.datetime | None:
        """The deadline for the current handler invocation (read-only).

        If the reaction was declared with a deadline duration ``D`` (see
        :deco:`reaction_with_deadline`), this returns the wall-clock instant by
        which the handler must complete, equal to :attr:`current_time` + ``D``.
        It is therefore anchored to :attr:`current_time` and stays fixed for the
        duration of the handler. The handler meets its deadline if it completes
        before the wall clock reaches this instant.

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        If no deadline was declared, or if the application is not yet executing
        (for example, when accessed during reaction declaration), this is
        ``None``.
        """
        return self.__sdk_reaction.deadline()

    @property
    def slack(self) -> datetime.timedelta:
        """The remaining slack before the deadline (read-only).

        This is the remaining wall-clock duration before the deadline (the
        :attr:`deadline` minus wall-clock now). Equivalently, for a declared
        deadline duration ``D`` it is ``D`` minus :attr:`lag`: the lag and the
        slack always sum to ``D``, so as the lag grows during the handler the
        slack shrinks by the same amount. The slack denotes how much further the
        :attr:`lag` may grow before the deadline is missed. A negative value
        means the deadline has already been missed: the wall clock has passed
        the deadline.

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        If no deadline was declared, or if the application is not executing (for
        example, when accessed during reaction declaration),
        :attr:`datetime.timedelta.max` is returned.
        """
        return self.__sdk_reaction.slack()

    @property
    def is_before_deadline(self) -> bool:
        """Whether the handler is still within its deadline (read-only).

        This is a reaction-scoped accessor and is only meaningful while the
        reaction handler executes; values read outside a handler must not be
        relied upon.

        Returns ``True`` while the wall clock has not yet reached the deadline
        (the :attr:`slack` is positive), and ``False`` once the deadline has
        been missed. If no deadline was declared, this is always ``True``.
        """
        return self.__sdk_reaction.is_before_deadline()


class Reaction(Element):
    def __init__(
        self,
        sdk_instance: sdk.Reaction,
        declaration: Callable[[], Callable[[], None]],
        source_location: sdk.SourceLocation,
    ) -> None:
        super().__init__(sdk_instance)
        self.__declaration = declaration
        self.__source_location = source_location

    def _assemble(self):
        sdk_reaction = self._get_sdk_instance(sdk.Reaction)
        handler = self.__declaration()

        if error_message := self.__check_handler_signature(sdk_reaction, handler):
            raise InvalidReactionHandler(
                f"{self.__source_location.file_}:{self.__source_location.start_line}: "
                f"{error_message}"
            )

        #: The handler that the reaction declaration returns.
        self.__handler: Callable[[], None] = handler

        # The native reaction must not hold the handler, which typically refers
        # to the reactor (see `_weak_method`). The reactor keeps this reaction
        # alive in its elements. The function below reads the handler directly,
        # because a call through `_weak_method` would add a function call to
        # each invocation of the reaction.
        ref = weakref.ref(self)
        fqn = sdk_reaction.fqn

        def call_handler() -> None:
            reaction = ref()
            if reaction is None:
                raise RuntimeError(
                    f"Reaction {fqn} was freed before the runtime called its handler."
                )
            reaction.__handler()

        sdk_reaction.set_handler(call_handler)

    @staticmethod
    def __check_handler_signature(
        sdk_reaction: sdk.Reaction, handler: object
    ) -> str | None:
        if handler is None:
            return (
                f"Reaction {sdk_reaction.fqn} has no reaction handler. "
                "Did you forget to return a handler from the reaction declaration?"
            )
        if not callable(handler):
            return (
                f"The reaction handler returned for reaction {sdk_reaction.fqn} "
                "is not callable."
            )

        try:
            signature = inspect.signature(handler)
        except (TypeError, ValueError):
            # An error during inspection can have many reasons, including that
            # the object is a bound C/C++ function. Since we cannot inspect
            # without a valid signature, we will just assume that the handler
            # is valid.
            return None

        # Check that, if there are keyword or positional arguments, they have a
        # default value.
        for parameter in signature.parameters.values():
            if (
                parameter.kind
                in (
                    parameter.POSITIONAL_ONLY,
                    parameter.POSITIONAL_OR_KEYWORD,
                    parameter.KEYWORD_ONLY,
                )
                and parameter.default is parameter.empty
            ):
                kind = (
                    "keyword"
                    if parameter.kind == parameter.KEYWORD_ONLY
                    else "positional"
                )
                return (
                    "Reaction handlers must be callable without arguments, "
                    f"but the handler for reaction {sdk_reaction.fqn} requires "
                    f"the {kind} argument {parameter.name}."
                )

        # Returning None means no errors
        return None

    def __call__(self) -> None:
        raise RuntimeError("Reactions may not be called directly")


class ReactionDeclaration(ElementDeclaration[Reaction], Generic[R_co]):
    """A declaration for a reaction.

    This is an implementation of the Python descriptor protocol. It is used
    to manage the declaration and instantiation of reactions. The complete
    protocol is split between this class and the `Reactor` base class.

    Reaction declarations are instantiated when the `@reaction` decorator is
    used (see :deco:`reaction`). The annotated function is expected to
    accept a reactor instance and a :class:`ReactionContext` as arguments
    and to return a reaction handler. The function is expected to use the
    given reaction context to declare the reaction's causal interface.

    Args:
        declaration: A callable that accepts a reactor and a reaction
            context as arguments and returns a reaction handler. The
            callable is responsible for declaring the reaction's triggers and
            effects using the provided reaction context.
        source_location: source location to be associated with the reaction
        deadline: An optional relative deadline for the reaction (see
            :deco:`reaction`).
    """

    def __init__(
        self,
        declaration: Callable[[R, ReactionContext], Callable[[], None]],
        source_location: sdk.SourceLocation,
        deadline: datetime.timedelta | None = None,
    ):
        def initialize(name: str, reactor: Reactor) -> Reaction:
            return reactor._add_reaction(
                name,
                lambda sdk_reaction: declaration(
                    cast(R, reactor), ReactionContext(sdk_reaction)
                ),
                source_location,
                deadline,
            )

        super().__init__(initialize, None)

    def __call__(self) -> None:
        raise RuntimeError("Reactions may not be called directly")


def _check_reaction_declaration(declaration: object) -> None:
    """Check that a declaration is usable as a reaction, or raise `TypeError`."""
    if isinstance(declaration, (staticmethod, classmethod)):
        raise TypeError("@reaction cannot be applied to a staticmethod or classmethod.")
    if not callable(declaration):
        raise TypeError("A reaction declaration must be callable.")

    try:
        signature = inspect.signature(declaration)
    except (TypeError, ValueError):
        # An error during inspection can have many reasons, including that
        # the object is a bound C/C++ function. Since we cannot inspect
        # without a valid signature, we will just assume that the declaration
        # is valid.
        return

    try:
        signature.bind(object(), object())
    except TypeError:
        raise TypeError(
            "A reaction declaration must accept exactly two positional "
            "arguments: self and a ReactionContext."
        ) from None


def _make_reaction_declaration(
    declaration: Callable[[R, ReactionContext], Callable[[], None]],
    source_location: sdk.SourceLocation,
    deadline: datetime.timedelta | None,
) -> ReactionDeclaration[R]:
    _check_reaction_declaration(declaration)
    return ReactionDeclaration[R](declaration, source_location, deadline)


def reaction(
    declaration: Callable[[R, ReactionContext], Callable[[], None]],
) -> ReactionDeclaration[R]:
    """Decorator that is used to declare reactions.

    Args:
        declaration: The decorated method. Must accept a
            :class:`~xronos.ReactionContext` as its first argument and return
            a reaction handler. Failing to return a handler will result in an
            exception when the reactor containing the reaction is initialized.

    To declare a reaction with a deadline, use :deco:`reaction_with_deadline`
    instead.
    """
    return _make_reaction_declaration(declaration, get_source_location(), None)


def reaction_with_deadline(
    *,
    deadline: datetime.timedelta,
) -> Callable[
    [Callable[[R, ReactionContext], Callable[[], None]]], ReactionDeclaration[R]
]:
    """Decorator that is used to declare reactions with a deadline.

    Args:
        deadline: A deadline relative to the current time of the triggering
            event. The deadline is missed if the handler does not complete
            within this duration.

    Raises:
        ValueError: If ``deadline`` is negative.

    To declare a reaction without a deadline, use :deco:`reaction` instead. The
    decorated method has the same requirements as for :deco:`reaction`.
    """
    _check_type(
        deadline, datetime.timedelta, param="deadline", func="reaction_with_deadline"
    )
    if deadline < datetime.timedelta(0):
        raise ValueError("A reaction deadline may not be negative.")

    source_location = get_source_location()

    def decorator(
        declaration: Callable[[R, ReactionContext], Callable[[], None]],
    ) -> ReactionDeclaration[R]:
        return _make_reaction_declaration(declaration, source_location, deadline)

    return decorator
