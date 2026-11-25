"""Shared helpers for tests that need a private copy of the model (opensim imported lazily)."""
import dataclasses


def model_copy(lm):
    """A private copy of the session model (never mutate lm.model in a test)."""
    import opensim as osim

    return osim.Model(lm.model)


def backend_for(lm, model):
    """A new OpenSimBackend on `model` (initialised here), reusing the other fields of `lm`."""
    from griplab.osim.backend import OpenSimBackend

    state = model.initSystem()
    return OpenSimBackend(dataclasses.replace(lm, model=model, state=state))
