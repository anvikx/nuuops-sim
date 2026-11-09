from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FiwareConnection:
    """Where and as whom the sim talks to Orion-LD. Defaults match the NuuOps config.

    Orion-LD runs with -multiservice, so the tenant headers pick the same tenant NuuOps reads.
    The context URL is sent as a Link header, so the entity bodies carry no @context.
    """

    base_url: str = "http://127.0.0.1:1026"
    tenant_service: str = "openiot"
    tenant_service_path: str = "/"
    context_url: str = "http://context/ngsi-context.jsonld"
    connect_timeout_s: float = 2.0
    read_timeout_s: float = 5.0

    def __post_init__(self) -> None:
        if not self.base_url.startswith("http://"):
            msg = f"base_url must start with http:// (no TLS client here), got {self.base_url}"
            raise ValueError(msg)
        if self.connect_timeout_s <= 0 or self.read_timeout_s <= 0:
            msg = "timeouts must be positive"
            raise ValueError(msg)
