import importlib


class ControllerError(RuntimeError):
    pass


def load_controller(config):
    try:
        module = importlib.import_module(config.controller_module)
        controller_type = getattr(module, config.controller_class)
        controller = controller_type(**dict(config.controller_parameters))
    except (ImportError, AttributeError, TypeError, ValueError) as exc:
        raise ControllerError("Cannot load controller: {}".format(exc))
    if not callable(getattr(controller, "reset", None)) or not callable(getattr(controller, "update", None)):
        raise ControllerError("Controller must define reset() and update()")
    return controller
