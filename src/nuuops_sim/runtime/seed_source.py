import hashlib

from numpy.random import Generator, SeedSequence, default_rng

NAME_HASH_BYTES = 8


class SeedSource:
    """One independent, repeatable random stream per component name."""

    def __init__(self, seed: int) -> None:
        self._seed = seed
        self._streams: dict[str, Generator] = {}

    def random_for(self, component: str) -> Generator:
        stream = self._streams.get(component)
        if stream is not None:
            return stream
        stream = default_rng(SeedSequence([self._seed, self._component_key(component)]))
        self._streams[component] = stream
        return stream

    def _component_key(self, component: str) -> int:
        # hashlib, not hash(): str hash is salted per process.
        digest = hashlib.sha256(component.encode("utf-8")).digest()
        return int.from_bytes(digest[:NAME_HASH_BYTES], "big")
