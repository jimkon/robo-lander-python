from PIL import Image

from ..utils.paths import sprite_path
from ..settings import LanderSettings


def load_collision_pixels(settings: LanderSettings) -> tuple[tuple[int, int], ...]:
    """Read the collision sprite in the order used by the distance checks."""
    with Image.open(sprite_path(settings.collision_sprite_filename)) as image:
        rgba = image.convert("RGBA")
    pixels = rgba.load()
    collision_pixels = []
    for x in range(rgba.width):
        for y in range(rgba.height):
            pixel = pixels[x, y]
            if pixel[3] == 0 or pixel[:3] != settings.collision_background_rgb:
                collision_pixels.append((x, y))
    return tuple(collision_pixels)


