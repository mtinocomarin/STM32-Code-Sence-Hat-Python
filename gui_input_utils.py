import tkinter as tk


def variable_text(variable):
    return str(variable._tk.globalgetvar(variable._name)).strip()


def parse_int_var(variable, label, minimum=None, maximum=None):
    raw = variable_text(variable)
    if raw == "":
        raise ValueError(f"{label} is required.")

    try:
        value = int(raw)
    except ValueError as exc:
        raise ValueError(f"{label} must be a whole number.") from exc

    if minimum is not None and value < minimum:
        raise ValueError(f"{label} must be at least {minimum}.")
    if maximum is not None and value > maximum:
        raise ValueError(f"{label} must be at most {maximum}.")
    return value


def parse_float_var(variable, label, minimum=None, maximum=None):
    raw = variable_text(variable)
    if raw == "":
        raise ValueError(f"{label} is required.")

    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"{label} must be a number.") from exc

    if minimum is not None and value < minimum:
        raise ValueError(f"{label} must be at least {minimum}.")
    if maximum is not None and value > maximum:
        raise ValueError(f"{label} must be at most {maximum}.")
    return value
