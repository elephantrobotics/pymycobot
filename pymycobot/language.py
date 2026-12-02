"""Language helpers shared by robot APIs."""

import locale
import os


def get_local_language():
    """Return the supported local language code, defaulting to English."""
    language = locale.getlocale()[0]
    if not language:
        for variable in ("LC_ALL", "LC_MESSAGES", "LANG"):
            value = os.environ.get(variable)
            if value:
                language = value.split(".", 1)[0].split("@", 1)[0]
                break
    if language not in ("zh_CN", "en_US"):
        return "en_US"
    return language
