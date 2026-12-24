"""Natural-language room/landmark parser for semantic navigation."""

import re
from typing import Dict, List


def parse_semantic_command(text: str, locations: Dict[str, dict]) -> List[str]:
    """Extract ordered canonical location keys mentioned in a free-form command.

    Example: "check the kitchen and study, then return to the dock"
             -> ['kitchen', 'study', 'dock']
    """
    low = ' ' + re.sub(r'[^a-z0-9\s]+', ' ', str(text).lower()) + ' '
    hits: List[tuple[int, int, str]] = []
    for key, meta in locations.items():
        aliases = sorted(set([key.replace('_', ' ')] + [str(a).lower() for a in meta.get('aliases', [])]),
                         key=len, reverse=True)
        for alias in aliases:
            pattern = r'\b' + re.escape(alias.strip()) + r'\b'
            for m in re.finditer(pattern, low):
                hits.append((m.start(), -len(alias), key))
    hits.sort()
    ordered: List[str] = []
    for _, _, key in hits:
        if not ordered or ordered[-1] != key:
            if key not in ordered:
                ordered.append(key)
    return ordered
