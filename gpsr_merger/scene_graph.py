"""Optional scene graph for the merger's dependency analysis.

``merge(..., scene=SceneGraph(...))`` replaces the flat ``room_of`` hook with
three things the place-only model cannot express:

* **Aliases.** ``"side tables"``, ``"Side_Table"`` and ``"the side table"`` all
  resolve to one node. Without this, two spellings of one placement never
  conflict, which can let a count run before an earlier command's pick or place
  (a wrong answer, not just extra travel).
* **Containment of any depth.** ``house > kitchen > counter > counter shelf``.
  Two places overlap iff one is an ancestor-or-self of the other.
* **Object categories.** ``pick cup`` and ``count apples`` at the same counter
  touch disjoint objects and need no ordering; ``count fruit`` and
  ``pick apple`` still conflict because ``apple`` is a fruit.

Everything the graph does not know is treated as *unknown*, which overlaps
everything. The graph therefore only removes orderings it can justify and
never hides a conflict that the place-only model would have caught, except
where it is told two names are different nodes.

Pure Python, no third-party dependencies (same rule as ``merger.py``). The
merger reaches the graph only through four methods, so any object exposing
``place``, ``contains``, ``object_extension`` and ``target_domain`` works.
"""

from typing import Dict, FrozenSet, Iterable, List, Mapping, Optional, Set

OBJECTS = "objects"
PEOPLE = "people"

# Words that mean "any object": their extension is unknown (overlaps all).
_ANY_OBJECT = frozenset({"object", "objects", "item", "items", "thing", "things", "anything"})
# Words that make a count/target refer to people rather than objects.
DEFAULT_PEOPLE_TERMS = frozenset(
    {
        "person", "people", "persons", "man", "men", "woman", "women", "child",
        "children", "kid", "kids", "guest", "guests", "boy", "boys", "girl", "girls",
        "human", "humans",
    }
)
_ARTICLES = ("the ", "a ", "an ", "some ")


def norm(text: object) -> Optional[str]:
    """Lowercase, ``_``/``-`` to space, drop a leading article, squeeze spaces."""
    if not isinstance(text, str):
        return None
    t = text.strip().lower().replace("_", " ").replace("-", " ")
    t = " ".join(t.split())
    for art in _ARTICLES:
        if t.startswith(art):
            t = t[len(art):]
    return t or None


def forms(text: object) -> Set[str]:
    """Singular/plural candidates of a normalised term (``dishes`` -> ``dish``)."""
    t = norm(text)
    if t is None:
        return set()
    out = {t}
    if t.endswith("ies") and len(t) > 4:
        out.add(t[:-3] + "y")
    if t.endswith("es") and len(t) > 3:
        out.add(t[:-2])
    if t.endswith("s") and len(t) > 2:
        out.add(t[:-1])
    return out


class SceneGraph:
    """Places as a containment forest, plus an object taxonomy.

    ``parent``      node -> containing node (``None`` for a root).
    ``aliases``     extra name -> node (spellings, plurals, beacon names).
    ``categories``  category -> object kinds (``"fruit": ["apple", "orange"]``).
    ``people_terms`` words that make a target refer to people.
    """

    def __init__(
        self,
        parent: Mapping[str, Optional[str]],
        aliases: Optional[Mapping[str, str]] = None,
        categories: Optional[Mapping[str, Iterable[str]]] = None,
        people_terms: Iterable[str] = DEFAULT_PEOPLE_TERMS,
    ):
        self._parent: Dict[str, Optional[str]] = {}
        for node, par in parent.items():
            n = norm(node)
            if n is None:
                raise ValueError(f"empty scene node name: {node!r}")
            self._parent[n] = norm(par)
        for n, par in list(self._parent.items()):
            if par is not None and par not in self._parent:
                self._parent[par] = None
        self._check_acyclic()

        self._names: Dict[str, str] = {}
        for n in self._parent:
            for f in forms(n):
                self._names.setdefault(f, n)
        for alias, node in (aliases or {}).items():
            target = norm(node)
            if target not in self._parent:
                raise ValueError(f"alias {alias!r} points at unknown node {node!r}")
            for f in forms(alias):
                self._names[f] = target  # explicit aliases win over plural guesses

        # term -> the object kinds it can denote. A kind denotes itself; a
        # category denotes all of its kinds. A word used as both (rare) gets
        # the union, which is the conservative choice.
        ext: Dict[str, Set[str]] = {}
        for cat, kinds in (categories or {}).items():
            ks = {k for k in (norm(x) for x in kinds) if k}
            for k in ks:
                for f in forms(k):
                    ext.setdefault(f, set()).add(k)
            for f in forms(cat):
                ext.setdefault(f, set()).update(ks)
        self._kinds: Dict[str, FrozenSet[str]] = {f: frozenset(v) for f, v in ext.items()}
        self._people = frozenset(f for t in people_terms for f in forms(t))

    # ---- construction helpers ----------------------------------------------

    @classmethod
    def from_dict(cls, spec: Mapping) -> "SceneGraph":
        """``{"parent": {...}, "aliases": {...}, "categories": {...}}``."""
        return cls(
            parent=spec.get("parent", {}),
            aliases=spec.get("aliases"),
            categories=spec.get("categories"),
            people_terms=spec.get("people_terms", DEFAULT_PEOPLE_TERMS),
        )

    def _check_acyclic(self) -> None:
        for start in self._parent:
            seen = set()
            n: Optional[str] = start
            while n is not None:
                if n in seen:
                    raise ValueError(f"containment cycle through {start!r}")
                seen.add(n)
                n = self._parent.get(n)

    # ---- the merger-facing contract ----------------------------------------

    def place(self, name: object) -> Optional[str]:
        """Canonical node for a free-text place, or ``None`` if unknown."""
        for f in sorted(forms(name), key=len, reverse=True):
            if f in self._names:
                return self._names[f]
        return None

    def ancestors(self, node: str) -> List[str]:
        """``node`` and every node containing it, nearest first."""
        out = []
        n: Optional[str] = node
        while n is not None:
            out.append(n)
            n = self._parent.get(n)
        return out

    def contains(self, outer: str, inner: str) -> bool:
        """True iff ``outer`` is ``inner`` or one of its ancestors."""
        return outer in self.ancestors(inner)

    def object_extension(self, term: object) -> Optional[FrozenSet[str]]:
        """Object kinds a term can denote, or ``None`` (unknown: any object)."""
        fs = forms(term)
        if not fs or fs & _ANY_OBJECT:
            return None
        hits = [self._kinds[f] for f in fs if f in self._kinds]
        if not hits:
            return None
        return frozenset().union(*hits)

    def target_domain(self, term: object) -> Optional[str]:
        """``"people"``, ``"objects"`` or ``None`` (could be either)."""
        fs = forms(term)
        if not fs:
            return None
        words = {w for f in fs for w in f.split()}
        if fs & self._people or words & self._people:
            return PEOPLE
        if self.object_extension(term) is not None or fs & _ANY_OBJECT:
            return OBJECTS
        return None
