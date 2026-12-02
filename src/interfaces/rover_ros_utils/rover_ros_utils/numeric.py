"""Small number helpers shared by the controllers and the adapters."""


def clamp(value, low, high):
    return low if value < low else high if value > high else value
